#ifndef GNSS_CHECKED_H
#define GNSS_CHECKED_H

//A number read from a file, as an int, without undefined behaviour. The
//readers cast what they parse to int, and (int)NaN or (int)1e300 is
//undefined in C++ (x86 gives INT_MIN; another compiler or flag may not),
//which a garbled file (a blank field, "1D+300") reaches. int_of is false
//for NaN and for a number no int holds; inside, it is the cast as before
//(towards zero), so a good file reads exactly as it did.

namespace gnss {

inline bool int_of(double x,int &v)
{
    if(!((x>-2147483649.0)&&(x<2147483648.0)))return false;
    v=(int)x;
    return true;
}

//(the same, a bad one given as fallback)
inline int int_or(double x,int fallback)
{
    int v=0;
    return int_of(x,v)?v:fallback;
}

}

#endif
