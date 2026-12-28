#ifndef GNSS_GUI_SHORTCUTS_H
#define GNSS_GUI_SHORTCUTS_H

//Keys for daily use: a View menu with a
//key for each tab, Ctrl+1 to Ctrl+9 for the first nine (Sky ... Plots),
//Ctrl+0 for the tenth (State) and Ctrl+L for the Log; the receiver's Start
//F5, Stop Shift+F5, Restart Ctrl+R; Export track Ctrl+E. The map's own
//(+ and - to zoom, F to follow the fix) are MapTab's, while it has the focus.
//Each key is said in its action's tooltip. No display needed:
//gnss_gui_daily_tests.

#include <QKeySequence>
#include <QList>
#include <QString>

class QAction;
class QMenu;
class QTabWidget;

namespace shortcuts {

//the key for the tab at INDEX (from 0): Ctrl+1 ... Ctrl+9, Ctrl+0 for the
//tenth, Ctrl+L for the eleventh (the Log); none past it
QKeySequence tab_key(int index);

//the View menu's actions, one a tab, in its order, added to MENU: each
//named as its tab, with its key, showing it (and giving the focus to what's
//in it, so the map's own keys work at once)
QList<QAction *> tab_actions(QTabWidget *tabs,QMenu *menu);

//"start gnss_receiver here with the settings (F5)": the action's key in its
//tooltip, as the desktop writes it (Ctrl+M, Shift+F5), once
void tip_with_key(QAction *a);

//the main window's own keys (the tabs' apart): ID, what it does, the key
struct Key
{
    const char *id;
    QString what;
    QKeySequence key;
};
const QList<Key> &main_keys();
//(one of them by its ID: "start", "stop", "restart", "export-track", "mark",
//"settings", "undo", "quit"; none if there's no such)
QKeySequence key(const char *id);

//the map's (MapTab's, while it or what's in it has the focus)
struct MapKeys
{
    QList<QKeySequence> zoom_in,zoom_out;
    QKeySequence follow;
};
const MapKeys &map_keys();

}

#endif
