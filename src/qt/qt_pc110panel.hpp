/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          IBM PC110 panel window: the parts of the machine that are not
 *          the screen or the keyboard (power switch, lid, dock, status
 *          LCD, MemoPad, TrackPoint). Step 4a: the switches; the rest are
 *          placeholders.
 */
#ifndef QT_PC110PANEL_HPP
#define QT_PC110PANEL_HPP

#include <QWidget>

class QCheckBox;
class QLabel;
class QPushButton;
class QTimer;
class PC110Lcd;

class PC110Panel : public QWidget {
    Q_OBJECT

public:
    explicit PC110Panel(QWidget *parent = nullptr);

private slots:
    void refresh();

private:
    QCheckBox *addSwitch(const QString &text, const char *control);

    PC110Lcd    *lcd_;
    QPushButton *power_;
    QPushButton *lid_;
    QLabel      *powerState_;
    QLabel      *battery_;
    QLabel      *rbat_;
    QTimer      *timer_;

    struct Switch {
        QCheckBox  *box;
        const char *control;
    };
    QList<Switch> switches_;
};

#endif
