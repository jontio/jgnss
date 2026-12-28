#ifndef GNSS_GUI_SATELLITETABLE_H
#define GNSS_GUI_SATELLITETABLE_H

//The Satellites tab: every satellite's raw data, a row each (a module with
//two bands, an LC29H: a row each band, the satellite's L5, E5a or B2a under
//its L1-band signal's), sortable, a C/N0 bar in its colour, and which
//systems to show.

#include "snapshot.h"

#include <QAbstractTableModel>
#include <QCheckBox>
#include <QStyledItemDelegate>
#include <QTableView>
#include <QWidget>

class SatModel:public QAbstractTableModel
{
    Q_OBJECT
public:
    enum Column {Id,Band,State,Cn0,El,Az,Used,Residual,Pseudorange,Carrier,Doppler,Locked,Multipath,Iono,Tropo,Loop,Nav,Eph,Iod,EphAge,Health,Columns};
    using QAbstractTableModel::QAbstractTableModel;
    int rowCount(const QModelIndex &parent=QModelIndex()) const override;
    int columnCount(const QModelIndex &parent=QModelIndex()) const override;
    QVariant data(const QModelIndex &index,int role) const override;
    QVariant headerData(int section,Qt::Orientation orientation,int role) const override;
    void set_sats(const QVector<SatInfo> &sats);
    const SatInfo &sat(int row) const {return rows.at(row);}
private:
    QVector<SatInfo> rows;
};

//the C/N0 column: a bar in the C/N0's colour with the number on it
class Cn0Delegate:public QStyledItemDelegate
{
    Q_OBJECT
public:
    using QStyledItemDelegate::QStyledItemDelegate;
    void paint(QPainter *p,const QStyleOptionViewItem &option,const QModelIndex &index) const override;
};

class QSortFilterProxyModel;

class SatelliteTable:public QWidget
{
    Q_OBJECT
public:
    explicit SatelliteTable(QWidget *parent=nullptr);
    void update_from(const Snapshot &s);
signals:
    void sat_chosen(const QString &id);
private:
    SatModel *model;
    QSortFilterProxyModel *proxy;
    QTableView *view;
    QCheckBox *show[5];//(G, E, C, J, S)
    QCheckBox *pause;
    QVector<SatInfo> last;
    void apply();
};

#endif
