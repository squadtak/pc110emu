/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          IBM PC110 panel window (see qt_pc110panel.hpp).
 *
 *          On top, a picture of the real machine above the keyboard with
 *          transparent controls over it: the TrackPoint (red) with its left
 *          (blue) and right (green) buttons on the left, the MemoPad in the
 *          middle, copies of the two buttons on the right. Below, the status
 *          LCD with its segment map, and the power switch and the outside
 *          world (lid, dock, the dock's FDD and CRT, AC). All changes go through pc110_ui_request() (made on the CPU
 *          thread, as the automation "machine" command).
 */
#include "qt_pc110panel.hpp"

#include <QCheckBox>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPixmap>
#include <QRegion>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

extern "C" {
#include <86box/pc110.h>
}

/* The status LCD (photo: hwnotes/photos/status_lcd_allon.png), drawn from the
   PMCU's display RAM (pc110_ui_lcd). What each bit lights:
   - 0040h-0043h: the four digits. From the firmware's character table
     (power.BIN D457h, e.g. "1" = 60h, "4" = 63h): bit 0 f, 1 g, 2 e, 3 the
     extra segment, 4 a, 5 b, 6 c, 7 d. The extra segment of 0041h is the
     colon, of 0043h the "%" (the firmware sets them with the digits).
   - 0044h bits 4-6: Num / Caps / Scroll Lock ("1", "A", up-down arrow),
     copied from the KBC's lock outputs (KBC P25/P26/P24 -> PMCU P37/P36/
     P35, schematic sheets 3/16/17; KBC D53Fh, PMCU D1EBh). On the real
     machine CapsLock lights "A", so the glass has "A" on bit 5 and "1" on
     bit 4. NumLock is Shift + NmLk on the PC110.
   - 0044h bits 0 and 1: taken as the battery frame and the arrow (bit 1
     blinks in the firmware); not checked.
   0040h/0042h bit 3 and 0044h bits 2, 3, 7 are never set by the firmware
   and match no symbol on the glass: taken as unused. */
class PC110Lcd : public QWidget {
public:
    explicit PC110Lcd(QWidget *parent = nullptr)
        : QWidget(parent)
    {
        setFixedSize(456, 80);
        setToolTip(tr("Status LCD (drawn from the power MCU's display RAM)"));
    }

    void setState(const uint8_t *ram, bool on)
    {
        if (on == on_ && !memcmp(ram, ram_, sizeof(ram_)))
            return;
        memcpy(ram_, ram, sizeof(ram_));
        on_ = on;
        update();
    }

protected:
    void paintEvent(QPaintEvent *) override
    {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);

        /* the glass */
        p.setPen(QPen(QColor(0x30, 0x30, 0x30), 2));
        p.setBrush(QColor(0xc8, 0xcc, 0xb4));
        p.drawRoundedRect(QRectF(1, 1, width() - 2, 76), 6, 6);

        for (int d = 0; d < 4; d++)
            digit(p, 16 + d * 46 + (d >= 2 ? 16 : 0), 12, ram_[d]);
        /* colon (0041h bit 3) and percent (0043h bit 3) */
        p.setPen(Qt::NoPen);
        p.setBrush(col(ram_[1] & 0x08));
        p.drawEllipse(QPointF(110, 30), 3, 3);
        p.drawEllipse(QPointF(110, 52), 3, 3);
        percent(p, 210, 46, ram_[3] & 0x08);
        /* battery frame (bit 0) and arrow (bit 1) */
        battery(p, 240, 18, ram_[4] & 0x01);
        arrow(p, 300, 39, ram_[4] & 0x02);
        /* Num ("1", bit 4), Caps ("A", bit 5), Scroll (up-down, bit 6) */
        house(p, 318, 16, "1", ram_[4] & 0x10);
        house(p, 364, 16, "A", ram_[4] & 0x20);
        updown(p, 412, 22, ram_[4] & 0x40);
    }

private:
    QColor col(bool lit) const
    {
        if (!on_)
            lit = false;
        return lit ? QColor(0x1c, 0x1e, 0x18) : QColor(0xbc, 0xc0, 0xa8);
    }

    /* a 7-segment digit, 34 x 56, slanted a little */
    void digit(QPainter &p, double x, double y, uint8_t v)
    {
        const double w = 30, h = 52, t = 6, k = 0.08;
        auto pt = [&](double px, double py) { return QPointF(x + px + (h - py) * k, y + py); };
        auto bar = [&](QPointF a, QPointF b, bool lit) {
            QLineF  l(a, b);
            QPointF n = QPointF(-l.dy(), l.dx()) / l.length() * (t / 2);
            QPointF u = QPointF(l.dx(), l.dy()) / l.length() * (t / 2);
            QPolygonF poly({ a + u, a + u * 2 + n, b - u * 2 + n, b - u, b - u * 2 - n, a + u * 2 - n });
            p.setPen(Qt::NoPen);
            p.setBrush(col(lit));
            p.drawPolygon(poly);
        };
        bar(pt(0, 0), pt(w, 0), v & 0x10);           /* a */
        bar(pt(w, 0), pt(w, h / 2), v & 0x20);       /* b */
        bar(pt(w, h / 2), pt(w, h), v & 0x40);       /* c */
        bar(pt(0, h), pt(w, h), v & 0x80);           /* d */
        bar(pt(0, h / 2), pt(0, h), v & 0x04);       /* e */
        bar(pt(0, 0), pt(0, h / 2), v & 0x01);       /* f */
        bar(pt(0, h / 2), pt(w, h / 2), v & 0x02);   /* g */
    }

    void percent(QPainter &p, double x, double y, bool lit)
    {
        p.setPen(QPen(col(lit), 2.5));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(x, y), 3, 3);
        p.drawEllipse(QPointF(x + 10, y + 12), 3, 3);
        p.drawLine(QPointF(x + 11, y - 3), QPointF(x - 1, y + 15));
    }

    void battery(QPainter &p, double x, double y, bool lit)
    {
        p.setPen(QPen(col(lit), 4));
        p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(x, y, 42, 40));
        p.setPen(Qt::NoPen);
        p.setBrush(col(lit));
        p.drawRect(QRectF(x + 42, y + 13, 8, 14));
    }

    void arrow(QPainter &p, double x, double y, bool lit)
    {
        p.setPen(Qt::NoPen);
        p.setBrush(col(lit));
        p.drawPolygon(QPolygonF({ QPointF(x - 9, y), QPointF(x + 9, y - 10), QPointF(x + 9, y + 10) }));
    }

    void house(QPainter &p, double x, double y, const char *label, bool lit)
    {
        QPolygonF poly({ QPointF(x + 21, y), QPointF(x + 42, y + 20), QPointF(x + 36, y + 20), QPointF(x + 36, y + 42),
                         QPointF(x + 6, y + 42), QPointF(x + 6, y + 20), QPointF(x, y + 20) });
        p.setPen(QPen(col(lit), 3));
        p.setBrush(Qt::NoBrush);
        p.drawPolygon(poly);
        p.setFont(QFont(font().family(), 12, QFont::Bold));
        p.drawText(QRectF(x + 6, y + 18, 30, 22), Qt::AlignCenter, label);
    }

    void updown(QPainter &p, double x, double y, bool lit)
    {
        p.setPen(QPen(col(lit), 3));
        p.setBrush(Qt::NoBrush);
        p.drawRoundedRect(QRectF(x, y, 34, 34), 5, 5);
        p.drawLine(QPointF(x + 17, y + 7), QPointF(x + 17, y + 27));
        p.drawLine(QPointF(x + 17, y + 6), QPointF(x + 11, y + 12));
        p.drawLine(QPointF(x + 17, y + 6), QPointF(x + 23, y + 12));
        p.drawLine(QPointF(x + 17, y + 28), QPointF(x + 11, y + 22));
        p.drawLine(QPointF(x + 17, y + 28), QPointF(x + 23, y + 22));
    }

    uint8_t ram_[PC110_LCD_BYTES] = {};
    bool    on_                   = false;
};

/* The four click buttons are two lines (pc110_ui_buttons): blue = left,
   green = right, one pair on each side of the MemoPad. A line is down while
   either of its buttons is held. */
static int pc110_held[4];

static void
pc110_send_buttons()
{
    pc110_ui_buttons(((pc110_held[0] || pc110_held[2]) ? 1 : 0) | ((pc110_held[1] || pc110_held[3]) ? 2 : 0));
}

/* A round click button over the picture: transparent, held while the mouse
   button is down on it (the strip draws the pressed look). */
class PC110Button : public QWidget {
public:
    PC110Button(int index, const QString &tip, int d, QWidget *parent)
        : QWidget(parent)
        , index_(index)
    {
        setFixedSize(d, d);
        setMask(QRegion(0, 0, d, d, QRegion::Ellipse));
        setCursor(Qt::PointingHandCursor);
        setToolTip(tip);
    }

protected:
    void mousePressEvent(QMouseEvent *e) override
    {
        if (e->button() == Qt::LeftButton)
            set(1);
    }
    void mouseReleaseEvent(QMouseEvent *e) override
    {
        if (e->button() == Qt::LeftButton)
            set(0);
    }

private:
    void set(int v)
    {
        pc110_held[index_] = v;
        pc110_send_buttons();
        parentWidget()->update();
    }

    int index_;
};

/* The TrackPoint: press on the red cap and drag; the offset from where it
   was pressed is the force on the stick (direction and strength), and the
   pointer keeps moving while it is held. Let go = no force. The widget is
   the cap only; the strip draws the drag. */
class PC110TrackPoint : public QWidget {
public:
    static constexpr int Range = 30; /* px of drag for full force */

    PC110TrackPoint(int d, QWidget *parent)
        : QWidget(parent)
    {
        setFixedSize(d, d);
        setMask(QRegion(0, 0, d, d, QRegion::Ellipse));
        setCursor(Qt::OpenHandCursor);
        setToolTip(tr("TrackPoint: press and drag the red cap; the further you drag, the faster the pointer moves"));
    }

    bool    held() const { return held_; }
    QPointF off() const { return off_; }

protected:
    void mousePressEvent(QMouseEvent *e) override
    {
        if (e->button() != Qt::LeftButton)
            return;
        held_  = true;
        start_ = e->position();
        setCursor(Qt::ClosedHandCursor);
        move(e->position());
    }
    void mouseMoveEvent(QMouseEvent *e) override
    {
        if (held_)
            move(e->position());
    }
    void mouseReleaseEvent(QMouseEvent *e) override
    {
        if (e->button() != Qt::LeftButton)
            return;
        held_ = false;
        off_  = QPointF();
        setCursor(Qt::OpenHandCursor);
        pc110_ui_trackpoint(0, 0);
        parentWidget()->update();
    }

private:
    void move(const QPointF &pos)
    {
        QPointF d   = pos - start_;
        double  len = std::hypot(d.x(), d.y());

        if (len > Range)
            d *= Range / len;
        off_ = d;
        pc110_ui_trackpoint((int) (d.x() * 1000.0 / Range), (int) (d.y() * 1000.0 / Range));
        parentWidget()->update();
    }

    bool    held_ = false;
    QPointF start_;
    QPointF off_;
};

/* The MemoPad: press and drag with the mouse to write (pc110_ui_memopad,
   0-1000 across and down the pad); the strip draws the pen. */
class PC110MemoPad : public QWidget {
public:
    explicit PC110MemoPad(QWidget *parent)
        : QWidget(parent)
    {
        setCursor(Qt::CrossCursor);
        setToolTip(tr("MemoPad: press and drag to write"));
    }

    bool    down() const { return down_; }
    QPointF pos() const { return pos_; }

protected:
    void mousePressEvent(QMouseEvent *e) override
    {
        if (e->button() != Qt::LeftButton)
            return;
        down_ = true;
        send(e->position());
    }
    void mouseMoveEvent(QMouseEvent *e) override
    {
        if (down_)
            send(e->position());
    }
    void mouseReleaseEvent(QMouseEvent *e) override
    {
        if (e->button() != Qt::LeftButton)
            return;
        down_ = false;
        pc110_ui_memopad(0, 0, 0);
        parentWidget()->update();
    }

private:
    void send(const QPointF &p)
    {
        const double x = std::clamp(p.x() / std::max(1, width() - 1), 0.0, 1.0);
        const double y = std::clamp(p.y() / std::max(1, height() - 1), 0.0, 1.0);

        pos_ = QPointF(x * (width() - 1), y * (height() - 1));
        pc110_ui_memopad(1, (int) std::lround(x * 1000), (int) std::lround(y * 1000));
        parentWidget()->update();
    }

    bool    down_ = false;
    QPointF pos_;
};

/* The strip above the keyboard: a picture of the real machine
   (qt/assets/pc110cont.png, 1709 x 395) with transparent controls laid over
   the TrackPoint, the four buttons and the MemoPad. Places are in the
   picture's pixels. */
class PC110Strip : public QWidget {
public:
    explicit PC110Strip(int width, QWidget *parent = nullptr)
        : QWidget(parent)
    {
        const QPixmap pix(":/assets/pc110cont.png");

        s_ = (double) width / ImgW;
        setFixedSize(width, (int) std::lround(ImgH * s_));
        pix_ = pix.scaled(size(), Qt::IgnoreAspectRatio, Qt::SmoothTransformation);

        tp_ = new PC110TrackPoint((int) std::lround(2 * CapR * s_), this);
        place(tp_, Tp);
        const int     bd    = (int) std::lround(2 * BtnR * s_);
        const QString left  = tr("Blue: left button");
        const QString right = tr("Green: right button");
        for (int i = 0; i < 4; i++)
            place(new PC110Button(i, (i & 1) ? right : left, bd, this), Btn[i]);
        memo_ = new PC110MemoPad(this);
        memo_->setGeometry(r(Memo));
    }

protected:
    void paintEvent(QPaintEvent *) override
    {
        QPainter p(this);

        p.setRenderHint(QPainter::Antialiasing);
        p.drawPixmap(0, 0, pix_);
        /* pressed buttons */
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(0, 0, 0, 110));
        for (int i = 0; i < 4; i++)
            if (pc110_held[i])
                p.drawEllipse(pt(Btn[i]), BtnR * s_, BtnR * s_);
        /* the TrackPoint while it is pushed */
        if (tp_->held()) {
            const QPointF c = pt(Tp);
            const QPointF o = tp_->off();

            p.setBrush(Qt::NoBrush);
            p.setPen(QPen(QColor(255, 255, 255, 90), 1, Qt::DashLine));
            p.drawEllipse(c, (double) PC110TrackPoint::Range, (double) PC110TrackPoint::Range);
            p.setPen(QPen(QColor(255, 255, 255, 170), 2));
            p.drawLine(c, c + o);
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(0xff, 0x60, 0x50, 170));
            p.drawEllipse(c + o, CapR * s_ * 0.8, CapR * s_ * 0.8);
        }
        /* the pen on the MemoPad */
        if (memo_->down()) {
            p.setPen(QPen(QColor(255, 255, 255, 200), 1.5));
            p.setBrush(QColor(0x30, 0x30, 0x30, 200));
            p.drawEllipse(memo_->geometry().topLeft() + memo_->pos(), 4.0, 4.0);
        }
    }

private:
    struct P {
        double x, y;
    };
    static constexpr double ImgW = 1709, ImgH = 395;
    static constexpr double BtnR = 43, CapR = 47;
    /* button centres: 0 left blue, 1 left green, 2 right blue, 3 right green */
    static constexpr P      Btn[4]  = { { 85, 95 }, { 299, 309 }, { 1448, 286 }, { 1600, 133 } };
    static constexpr P      Tp      = { 192, 202 };
    static constexpr double Memo[4] = { 547, 30, 1165, 365 }; /* x0, y0, x1, y1 */

    QPointF pt(const P &c) const { return QPointF(c.x * s_, c.y * s_); }
    QRect   r(const double *m) const
    {
        return QRect(QPoint((int) (m[0] * s_), (int) (m[1] * s_)), QPoint((int) (m[2] * s_), (int) (m[3] * s_)));
    }
    void place(QWidget *w, const P &c)
    {
        w->move((int) std::lround(c.x * s_ - w->width() / 2.0), (int) std::lround(c.y * s_ - w->height() / 2.0));
    }

    double           s_ = 1;
    QPixmap          pix_;
    PC110TrackPoint *tp_;
    PC110MemoPad    *memo_;
};

PC110Panel::PC110Panel(QWidget *parent)
    : QWidget(parent, Qt::Window)
{
    setWindowTitle(tr("PC110 panel"));

    auto *root = new QVBoxLayout(this);

    /* the strip above the keyboard: TrackPoint, buttons, MemoPad */
    root->addWidget(new PC110Strip(618), 0, Qt::AlignHCenter);

    /* below: the status LCD with the machine's state under it, and the
       power switch and the outside world in a box at the side */
    auto *row  = new QHBoxLayout;
    auto *left = new QVBoxLayout;

    lcd_ = new PC110Lcd;
    left->addWidget(lcd_);
    powerState_ = new QLabel;
    left->addWidget(powerState_);
    left->addStretch();
    row->addLayout(left);

    auto *side = new QGroupBox(tr("Power and devices"));
    auto *sl   = new QVBoxLayout(side);
    power_     = new QPushButton(tr("Power switch"));
    power_->setToolTip(tr("Running or suspended: power off. Off: power on (cold start)."));
    connect(power_, &QPushButton::clicked, this, []() { pc110_ui_request("power", "press"); });
    sl->addWidget(power_);
    /* the lid: the button says what it will do */
    lid_ = new QPushButton(tr("Lid close"));
    lid_->setToolTip(tr("Closing the lid suspends the machine (at the DOS prompt, say); opening it resumes."));
    connect(lid_, &QPushButton::clicked, this, []() { pc110_ui_request("lid", (pc110_ui_get("lid") > 0) ? "0" : "1"); });
    sl->addWidget(lid_);
    sl->addWidget(addSwitch(tr("AC adapter"), "ac"));
    auto *bat = addSwitch(tr("Battery pack"), "battery");
    bat->setToolTip(tr("Take the battery out or put it back (in suspend: a battery swap on the resume battery)."));
    sl->addWidget(bat);
    battery_ = new QLabel;
    sl->addWidget(battery_);
    rbat_ = new QLabel;
    rbat_->setToolTip(tr("The resume battery holds a suspended machine for a few minutes while neither AC nor the battery is there. "
                         "It charges while the machine runs. (Hold time not measured: taken as 5 minutes.)"));
    sl->addWidget(rbat_);
    sl->addWidget(addSwitch(tr("Docked"), "dock"));
    sl->addWidget(addSwitch(tr("Dock: floppy drive"), "fdd"));
    sl->addWidget(addSwitch(tr("Dock: CRT monitor"), "crt"));
    sl->addStretch();
    row->addWidget(side, 0, Qt::AlignTop);

    root->addLayout(row);

    timer_ = new QTimer(this);
    connect(timer_, &QTimer::timeout, this, &PC110Panel::refresh);
    timer_->start(100);
    refresh();
}

/* PC110_PANEL_SHOT=<file.png>: save the window's picture now and then (for
   the automated tests, which cannot see the desktop) */
static void
pc110_panel_shot(QWidget *w)
{
    static int n = 0;
    const char *f = getenv("PC110_PANEL_SHOT");

    if (f && ((n++ % 10) == 0))
        w->grab().save(QString::fromLocal8Bit(f));
}

QCheckBox *
PC110Panel::addSwitch(const QString &text, const char *control)
{
    auto *box = new QCheckBox(text);

    /* clicked: only the user's changes are sent, not refresh()'s */
    connect(box, &QCheckBox::clicked, this, [control](bool on) { pc110_ui_request(control, on ? "1" : "0"); });
    switches_.append({ box, control });
    return box;
}

void
PC110Panel::refresh()
{
    const bool present = pc110_ui_present();

    pc110_panel_shot(this);
    {
        uint8_t ram[PC110_LCD_BYTES];
        const int on = pc110_ui_lcd(ram);

        lcd_->setState(ram, on != 0);
    }
    setEnabled(present);
    if (!present) {
        powerState_->setText(tr("(not a PC110)"));
        return;
    }
    switch (pc110_ui_get("power")) {
        case 0:
            powerState_->setText(tr("State: running"));
            break;
        case 1:
            powerState_->setText(tr("State: suspended"));
            break;
        default:
            powerState_->setText(tr("State: power off"));
            break;
    }
    {
        const int lid = pc110_ui_get("lid");

        lid_->setText((lid == 0) ? tr("Lid open") : tr("Lid close"));
    }
    {
        const int in   = pc110_ui_get("battery");
        const int full = pc110_ui_get("rbat_full");
        const int left = pc110_ui_get("rbat");

        battery_->setText((in > 0) ? tr("Battery charge: %1 %").arg(pc110_ui_get("charge")) : tr("Battery charge: (no battery)"));
        rbat_->setText(tr("Resume battery: %1:%2 left (%3 %)")
                           .arg(left / 60)
                           .arg(left % 60, 2, 10, QChar('0'))
                           .arg((full > 0) ? (left * 100 + full / 2) / full : 0));
    }
    const int docked = pc110_ui_get("dock");
    for (const auto &s : switches_) {
        const int v = pc110_ui_get(s.control);

        if (v >= 0) {
            const QSignalBlocker block(s.box);
            s.box->setChecked(v != 0);
        }
        /* the floppy drive and the CRT are on the dock */
        if (!strcmp(s.control, "fdd") || !strcmp(s.control, "crt"))
            s.box->setEnabled(docked > 0);
    }
}
