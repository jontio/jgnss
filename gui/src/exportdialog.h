#ifndef GNSS_GUI_EXPORTDIALOG_H
#define GNSS_GUI_EXPORTDIALOG_H

//Export points (the Points tab's Export..., File, Export points...): which
//points (those chosen or all), the format, the datum (the map's by default,
//WGS84 now when it shows UTM, which isn't offered; NZTM2000 for the
//surveyors' formats) and the height system (NZVD2016 by
//default), with a preview of the file's first lines and the points that
//can't be put in that datum named. The choices are remembered for next
//time. pointsexport.h writes the file.

#include "pointsexport.h"

#include <QDialog>

class QCheckBox;
class QComboBox;
class QLabel;
class QPlainTextEdit;
class QPushButton;
class QRadioButton;

class ExportDialog:public QDialog
{
    Q_OBJECT
public:
    //(ROWS: the points chosen on the Points tab; none, all of them)
    ExportDialog(SurveyPoints *points,const QList<int> &rows,QWidget *parent=nullptr);
    pointsexport::Options options() const;
    //(the points it'll write: those chosen, or all; and the routes with them)
    QVector<SurveyPoint> chosen_points() const;
    QVector<SurveyRoute> chosen_routes() const;
    //(Export...: the file asked for and written; false if cancelled or it
    //failed, which it said)
    bool save();
private:
    SurveyPoints *points;
    QList<int> rows;
    QRadioButton *some,*all;
    QCheckBox *with_routes,*header;
    QComboBox *format,*datum,*heights;
    QPlainTextEdit *preview;
    QLabel *notes;
    QPushButton *export_b;
    //(the datum chosen is kept for each kind of format: GPX and KML's, WGS84
    //now by default, apart from the rest's, the map's by default)
    bool wgs_group=false;
    int wgs_datum=-1,other_datum=-1;
    //(the datum list set to WANT, or the format's default when it hasn't it)
    void choose_datum(int want);
    void format_changed();
    void refresh();
};

#endif
