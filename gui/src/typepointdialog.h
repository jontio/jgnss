#ifndef GNSS_GUI_TYPEPOINTDIALOG_H
#define GNSS_GUI_TYPEPOINTDIALOG_H

//Type a point (the Map tab's Type a point..., a hand-placed point's Type
//its position...): a design point (exact: a peg from a plan, a mark's
//published coordinates) or a rough place on the map; its coordinates in
//NZGD2000 (degrees), NZTM2000 (northing, easting) or the map's, as it shows
//them in the default datum (kept in it and its epoch then: MapDatum::kept,
//so a later default doesn't move it); and its
//height, saying which system it's in: NZVD2016 (what LINZ publishes),
//ellipsoidal or EGM96. The height is turned into an ellipsoidal one with
//that system's geoid at the point itself (heights.h), shown as it's typed.

#include <QDialog>

class SurveyPoints;
class QComboBox;
class QLabel;
class QLineEdit;
class QRadioButton;

class TypePointDialog:public QDialog
{
    Q_OBJECT
public:
    //(ROW: a point put there by hand to type again; -1, a new one)
    TypePointDialog(SurveyPoints *points,int row=-1,QWidget *parent=nullptr);
    //(the point added or typed again: its row, -1 none)
    int result_row() const {return done_row;}
    //(for --dialog-shot: filled in as an example, its coordinates' choice
    //COORDS_KEY: "nzgd2000", "nztm2000", "default" (the map's))
    void fill(const QString &name,double lat,double lon,double height,int system,const QString &note,
              const QString &coords_key="nzgd2000");
private:
    SurveyPoints *points;
    int row;
    int done_row=-1;
    QLineEdit *name,*a,*b,*height,*note;
    QLabel *a_label,*b_label,*heights_now,*warn;
    QComboBox *coords,*system;
    QRadioButton *design,*rough;
    //(the place typed, NZGD2000 or the map's: false if it isn't one)
    bool place(double &lat,double &lon,QString &why) const;
    void refresh();
    void accept_it();
};

#endif
