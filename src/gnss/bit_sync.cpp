#include "bit_sync.h"
#include "octave_compat.h"

#include <cmath>
#include <cstdio>

namespace gnss {

BitSync::BitSync()
{
    set_row_size(25);
}

void BitSync::set_row_size(int r)
{
    rows=r;
    matrix.assign(rows*bit_sync_matrix_col_size,0);
    trans.assign(rows*bit_sync_matrix_col_size,0);
    trans_pos=0;
    for(int &c:counts)c=0;
    prev_bit=-1;
}

void BitSync::reset()
{
    set_row_size(rows);
    row=1;
    col=1;
    row_start=0;
    bit_ave=0;
    ml_fill=0;
    ml_e.clear();
    ml_pos=ml_frames=0;
    for(int i=0;i<20;i++)
    {
        ml_sum[i]=0;
        for(int j=0;j<20;j++)ml_cross[i][j]=0;
    }
    ml_last_t=0;
}

void BitSync::force_place(int place)
{
    const int C=bit_sync_matrix_col_size;
    row_start=((((col-1-place)%C)+C)%C)+1;
    bit_ave=0;
}

void BitSync::ml_frame()
{
    //the frame before last is ml_ring[0..19] (cols 1..20) and the last is
    //ml_ring[20..39]. A bit starting at col c of the earlier one is
    //ml_ring[c-1..c+18], and all of them have ended now
    std::array<double,20> e;
    cd pre[41];
    pre[0]=0;
    for(int i=0;i<40;i++)pre[i+1]=pre[i]+ml_ring[i];
    for(int c=0;c<20;c++)e[c]=std::norm(pre[c+20]-pre[c]);
    if((int)ml_e.size()<ml_window)ml_e.resize(ml_window);
    const bool full=ml_frames>=(size_t)ml_window;
    if(full)
    {
        const std::array<double,20> &o=ml_e[ml_pos];
        for(int i=0;i<20;i++)
        {
            ml_sum[i]-=o[i];
            for(int j=i;j<20;j++)ml_cross[i][j]-=o[i]*o[j];
        }
    }
    ml_e[ml_pos]=e;
    for(int i=0;i<20;i++)
    {
        ml_sum[i]+=e[i];
        for(int j=i;j<20;j++)ml_cross[i][j]+=e[i]*e[j];
    }
    ml_pos=(ml_pos+1)%ml_window;
    if(!full)ml_frames++;
    if(ml_pos==0)
    {
        //add them up again now and then so rounding doesn't build up
        for(int i=0;i<20;i++)
        {
            ml_sum[i]=0;
            for(int j=0;j<20;j++)ml_cross[i][j]=0;
        }
        for(size_t f=0;f<ml_frames;f++)for(int i=0;i<20;i++)
        {
            ml_sum[i]+=ml_e[f][i];
            for(int j=i;j<20;j++)ml_cross[i][j]+=ml_e[f][i]*ml_e[f][j];
        }
    }
    ml_decide();
}

void BitSync::ml_decide()
{
    const double n=(double)ml_frames;
    if(n<std::max(3,ml_min_bits))return;
    int b=0;
    for(int c=1;c<20;c++)if(ml_sum[c]>ml_sum[b])b=c;
    //paired t of b's energies against c's
    auto t_of=[&](int x,int y)->double
    {
        const int i=std::min(x,y),j=std::max(x,y);
        const double m=(ml_sum[x]-ml_sum[y])/n;
        const double ss=ml_cross[x][x]+ml_cross[y][y]-2*ml_cross[i][j];//sum of (ex-ey)^2
        const double v=(ss-n*m*m)/(n-1);
        if(v<=0)return (m>0)?1e9:-1e9;
        return m/std::sqrt(v/n);
    };
    double t_min=1e18;
    for(int c=0;c<20;c++)if(c!=b)t_min=std::min(t_min,t_of(b,c));
    ml_last_t=t_min;
    int next=row_start;
    if(row_start<1)
    {
        if(t_min>=ml_threshold)next=b+1;
    }
    else if(b+1!=row_start)
    {
        if(t_of(b,row_start-1)>=ml_threshold)next=b+1;
    }
    if(next!=row_start)
    {
        if(log)
        {
            char buf[96];
            snprintf(buf,sizeof(buf),"bit sync change was %d now %d (after %d bits, t %.1f)",row_start,next,(int)n,t_min);
            log(buf);
        }
        row_start=next;
    }
}

bool BitSync::update(const std::vector<cd> &points)
{
    const int C=bit_sync_matrix_col_size;
    bool got_bit=false;
    bit_points.assign(points.size(),cd(NAN,NAN));
    prn_numbers.assign(points.size(),0);
    for(size_t n=0;n<points.size();n++)
    {
        const cd point=points[n];

        //put point into bit sync matrix
        col=(col%C)+1;
        if(col==1)row=(row%rows)+1;
        matrix[(row-1)*C+(col-1)]=heaviside_bit(point.real());

        //find col with most bit transitions
        int val_max=0;
        int val_max_k_next=1;
        if(ml)
        {
            if(ml_fill<40)ml_ring[ml_fill++]=point;
            else
            {
                for(int i=0;i<39;i++)ml_ring[i]=ml_ring[i+1];
                ml_ring[39]=point;
            }
            if((col==C)&&(ml_fill==40))ml_frame();
            val_max_k_next=row_start;
        }
        else if(robust)
        {
            int b=heaviside_bit(point.real());
            int t=(prev_bit>=0)?(b^prev_bit):0;
            prev_bit=b;
            //trans is a whole number of rows so the entry here is this col's
            counts[col-1]+=t-trans[trans_pos];
            trans[trans_pos]=(uint8_t)t;
            trans_pos=(trans_pos+1)%(int)trans.size();
            int best=0;
            for(int k=1;k<C;k++)if(counts[k]>counts[best])best=k;
            //no bits until there have been a few transitions in one column
            if(row_start<1)val_max_k_next=(counts[best]>=4)?best+1:0;
            else if(counts[best]>=counts[row_start-1]+3)val_max_k_next=best+1;
            else val_max_k_next=row_start;
        }
        else for(int k=1;k<=C;k++)
        {
            int k_next=(k%C)+1;
            int val=0;
            if(k_next==1)
            {
                //col k of a row with col 1 of the next row
                for(int r=1;r<rows;r++)val+=matrix[(r-1)*C+(k-1)]^matrix[r*C+(k_next-1)];
            }
            else
            {
                for(int r=1;r<=rows;r++)val+=matrix[(r-1)*C+(k-1)]^matrix[(r-1)*C+(k_next-1)];
            }
            if(val>val_max)
            {
                val_max=val;
                val_max_k_next=k_next;
            }
        }
        if((row_start!=val_max_k_next)&&log&&!ml)
        {
            char buf[64];
            snprintf(buf,sizeof(buf),"bit sync change was %d now %d",row_start,val_max_k_next);
            log(buf);
        }
        row_start=val_max_k_next;

        //when point of start of bit arrives
        if(row_start==col)
        {
            bit_ave=bit_ave/(double)C;

            //add bit to return. we probably will only get one bit
            //at most per call but anyway.
            got_bit=true;
            bit_points[n]=bit_ave;

            bit_ave=0;
        }
        if((robust||ml)&&(row_start<1))bit_ave=0;
        bit_ave=bit_ave+point;

        //add return of what prn number this is 0..19
        prn_numbers[n]=(int)octave_mod(col-row_start,C);
    }
    return got_bit;
}

}
