#include "shortcuts.h"

#include <QAction>
#include <QMenu>
#include <QTabWidget>

namespace shortcuts {

QKeySequence tab_key(int index)
{
    if((index>=0)&&(index<9))return QKeySequence(Qt::CTRL|(Qt::Key)(Qt::Key_1+index));
    if(index==9)return QKeySequence(Qt::CTRL|Qt::Key_0);
    if(index==10)return QKeySequence(Qt::CTRL|Qt::Key_L);
    return QKeySequence();
}

QList<QAction *> tab_actions(QTabWidget *tabs,QMenu *menu)
{
    QList<QAction *> v;
    for(int i=0;i<tabs->count();i++)
    {
        QWidget *w=tabs->widget(i);
        QAction *a=menu->addAction(tabs->tabIcon(i),tabs->tabText(i));
        a->setObjectName("view "+tabs->tabText(i).toLower());
        a->setShortcut(tab_key(i));
        a->setToolTip(QString("the %1 tab").arg(tabs->tabText(i)));
        tip_with_key(a);
        //(by the page, not its place: a tab moved or added keeps its own)
        QObject::connect(a,&QAction::triggered,tabs,[tabs,w]
        {
            tabs->setCurrentWidget(w);
            //(what's in it takes the keys: the map's + - and F)
            w->setFocus(Qt::ShortcutFocusReason);
        });
        v.push_back(a);
    }
    return v;
}

void tip_with_key(QAction *a)
{
    if(a->shortcut().isEmpty())return;
    const QString k=a->shortcut().toString(QKeySequence::NativeText);
    QString t=a->toolTip();
    //(QAction's tooltip is its text with the & taken out when none's set)
    if(t.isEmpty())t=a->text().remove('&');
    if(t.endsWith(" ("+k+")"))return;
    a->setToolTip(t+" ("+k+")");
}

const QList<Key> &main_keys()
{
    static const QList<Key> keys={
        {"start","Start the receiver",QKeySequence(Qt::Key_F5)},
        {"stop","Stop the receiver",QKeySequence(Qt::SHIFT|Qt::Key_F5)},
        {"restart","Restart the receiver",QKeySequence(Qt::CTRL|Qt::Key_R)},
        {"export-track","Export the track",QKeySequence(Qt::CTRL|Qt::Key_E)},
        {"mark","Mark a point",QKeySequence(Qt::CTRL|Qt::Key_M)},
        {"settings","Settings",QKeySequence(QKeySequence::Preferences)},
        {"undo","Undo (the survey points)",QKeySequence(QKeySequence::Undo)},
        {"quit","Quit",QKeySequence(QKeySequence::Quit)}};
    return keys;
}

QKeySequence key(const char *id)
{
    for(const Key &k:main_keys())if(qstrcmp(k.id,id)==0)return k.key;
    return QKeySequence();
}

const MapKeys &map_keys()
{
    //(+ is Shift and = on many keyboards: = zooms in too, as the number pad's +)
    static const MapKeys k={{QKeySequence(Qt::Key_Plus),QKeySequence(Qt::Key_Equal)},
                            {QKeySequence(Qt::Key_Minus)},
                            QKeySequence(Qt::Key_F)};
    return k;
}

}
