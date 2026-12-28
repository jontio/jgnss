#ifndef GNSS_GUI_STATETAB_H
#define GNSS_GUI_STATETAB_H

//The State tab: what the receiver keeps for its next run (its state, one for
//each input: ReceiverSettings::input_state_dir). What it has learnt about the
//receiver, each value as the state had it or as this run has worked it out,
//when it was measured and from how many fixes; and the satellites' data it
//holds, each system's ephemerides and almanacs and how old. From the
//receiver while it runs, else read from the folder.

#include "snapshot.h"

#include <QWidget>

class QLabel;
class QTableWidget;

class StateTab:public QWidget
{
    Q_OBJECT
public:
    explicit StateTab(QWidget *parent=nullptr);
    //what: which input's it is ("the SDRplay's"...)
    void show_state(const StateInfo &st,const QString &what);
private:
    QLabel *head;
    QTableWidget *learned,*held;
    QLabel *foot;
};

#endif
