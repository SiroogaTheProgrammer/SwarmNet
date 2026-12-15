#include "WindowFrame.h"

#include <QAbstractButton>
#include <QApplication>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QSettings>
#include <QWindow>

#include "Theme.h"

namespace {
constexpr int kEdge = 6;       // resize grip width at the window border, px
constexpr double kBtn = 30;    // window button diameter
constexpr double kGap = 6;
}  // namespace

bool frame::customFrame() {
    if (qEnvironmentVariableIntValue("SWARMNET_NATIVE_FRAME") == 1) return false;
    return !QSettings().value(QStringLiteral("window/nativeFrame"), false).toBool();
}

// ---------------------------------------------------------------- buttons

WindowButtons::WindowButtons(QWidget *parent) : QWidget(parent) {
    setMouseTracking(true);
    setAttribute(Qt::WA_TranslucentBackground);
    setFocusPolicy(Qt::NoFocus);
    setToolTip(QString());
    setFixedSize(sizeHint());
}

QSize WindowButtons::sizeHint() const { return QSize(int(3 * kBtn + 2 * kGap + 2), int(kBtn + 2)); }

QRectF WindowButtons::button(int i) const { return QRectF(1 + i * (kBtn + kGap), 1, kBtn, kBtn); }

int WindowButtons::hit(QPointF p) const {
    for (int i = 0; i < 3; ++i)
        if (button(i).contains(p)) return i;
    return -1;
}

void WindowButtons::paintEvent(QPaintEvent *) {
    using namespace theme;
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const bool maxed = window()->isMaximized() || window()->isFullScreen();
    const bool active = window()->isActiveWindow();
    for (int i = 0; i < 3; ++i) {
        const QRectF r = button(i);
        const bool hot = hover_ == i, down = pressed_ == i && hot;
        QColor fill = i == 2 && hot ? kSignal : QColor(255, 255, 255, hot ? (down ? 40 : 26) : 10);
        p.setPen(QPen(QColor(255, 255, 255, hot ? 34 : 18), 1));
        p.setBrush(fill);
        p.drawEllipse(r.adjusted(0.5, 0.5, -0.5, -0.5));
        QColor ink = hot ? kBone : (active ? kDim : QColor(kDim.red(), kDim.green(), kDim.blue(), 140));
        p.setPen(QPen(ink, 1.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.setBrush(Qt::NoBrush);
        const QPointF c = r.center();
        const double s = 4.5;
        if (i == 0) {
            p.drawLine(QPointF(c.x() - s, c.y()), QPointF(c.x() + s, c.y()));
        } else if (i == 1) {
            if (maxed) {  // restore: two offset squares
                p.drawRoundedRect(QRectF(c.x() - s, c.y() - s + 2, 2 * s - 2, 2 * s - 2), 1.5, 1.5);
                QPainterPath back;
                back.moveTo(c.x() - s + 2, c.y() - s);
                back.lineTo(c.x() + s, c.y() - s);
                back.lineTo(c.x() + s, c.y() + s - 2);
                p.drawPath(back);
            } else {
                p.drawRoundedRect(QRectF(c.x() - s, c.y() - s, 2 * s, 2 * s), 2, 2);
            }
        } else {
            p.drawLine(QPointF(c.x() - s, c.y() - s), QPointF(c.x() + s, c.y() + s));
            p.drawLine(QPointF(c.x() + s, c.y() - s), QPointF(c.x() - s, c.y() + s));
        }
    }
}

void WindowButtons::mouseMoveEvent(QMouseEvent *e) {
    const int h = hit(e->position());
    if (h != hover_) {
        hover_ = h;
        static const char *tips[] = {"Minimise", "Maximise", "Close"};
        setToolTip(h < 0 ? QString() : tr(tips[h]));
        update();
    }
}

void WindowButtons::leaveEvent(QEvent *) {
    hover_ = -1;
    update();
}

void WindowButtons::mousePressEvent(QMouseEvent *e) {
    if (e->button() != Qt::LeftButton) return;
    pressed_ = hit(e->position());
    update();
}

void WindowButtons::mouseReleaseEvent(QMouseEvent *e) {
    const int h = hit(e->position());
    const int was = pressed_;
    pressed_ = -1;
    update();
    if (e->button() != Qt::LeftButton || h < 0 || h != was) return;
    QWidget *w = window();
    if (h == 0) w->showMinimized();
    else if (h == 1) w->isMaximized() ? w->showNormal() : w->showMaximized();
    else w->close();
}

// ---------------------------------------------------------------- frame

WindowFrame::WindowFrame(QWidget *window, QList<QWidget *> dragAreas) : QObject(window), window_(window) {
    for (QWidget *w : dragAreas) drag_ << w;
    // the QWindow is made on show (and remade if the flags change): attach to it then
    if (QWindow *h = window_->windowHandle()) h->installEventFilter(this);
    window_->installEventFilter(this);  // also repaints the buttons on maximise / activation
}

Qt::Edges WindowFrame::edgesAt(QPoint p) const {
    Qt::Edges e;
    if (window_->isMaximized() || window_->isFullScreen()) return e;
    if (p.x() < kEdge) e |= Qt::LeftEdge;
    if (p.x() >= window_->width() - kEdge) e |= Qt::RightEdge;
    if (p.y() < kEdge) e |= Qt::TopEdge;
    if (p.y() >= window_->height() - kEdge) e |= Qt::BottomEdge;
    return e;
}

bool WindowFrame::inDragArea(QPoint p) const {
    QWidget *at = window_->childAt(p);
    if (!at) return false;
    // a press on something interactive (a button, the window buttons) is its own
    for (QWidget *w = at; w && w != window_; w = w->parentWidget()) {
        if (qobject_cast<QAbstractButton *>(w) || qobject_cast<WindowButtons *>(w)) return false;
        for (const auto &d : drag_)
            if (d == w) return true;
    }
    return false;
}

static Qt::CursorShape cursorFor(Qt::Edges e) {
    if (e == (Qt::LeftEdge | Qt::TopEdge) || e == (Qt::RightEdge | Qt::BottomEdge)) return Qt::SizeFDiagCursor;
    if (e == (Qt::RightEdge | Qt::TopEdge) || e == (Qt::LeftEdge | Qt::BottomEdge)) return Qt::SizeBDiagCursor;
    if (e & (Qt::LeftEdge | Qt::RightEdge)) return Qt::SizeHorCursor;
    return Qt::SizeVerCursor;
}

bool WindowFrame::eventFilter(QObject *o, QEvent *e) {
    if (o == window_) {
        if (e->type() == QEvent::Show || e->type() == QEvent::WinIdChange)
            if (QWindow *h = window_->windowHandle()) {
                h->removeEventFilter(this);
                h->installEventFilter(this);
            }
        if (e->type() == QEvent::WindowStateChange || e->type() == QEvent::ActivationChange)
            for (WindowButtons *b : window_->findChildren<WindowButtons *>()) b->update();
        return false;
    }
    QWindow *h = window_->windowHandle();
    if (o != h) return false;
    switch (e->type()) {
    case QEvent::MouseMove: {
        auto *m = static_cast<QMouseEvent *>(e);
        if (m->buttons() != Qt::NoButton) break;
        const Qt::Edges ed = edgesAt(m->position().toPoint());
        if (ed != cursorEdges_) {  // one override cursor at most: change it, never stack a second
            const bool had = bool(cursorEdges_);
            cursorEdges_ = ed;
            if (ed && had) QApplication::changeOverrideCursor(cursorFor(ed));
            else if (ed) QApplication::setOverrideCursor(cursorFor(ed));
            else QApplication::restoreOverrideCursor();
        }
        break;
    }
    case QEvent::Leave:
        if (cursorEdges_) {
            cursorEdges_ = {};
            QApplication::restoreOverrideCursor();
        }
        break;
    case QEvent::MouseButtonPress: {
        auto *m = static_cast<QMouseEvent *>(e);
        if (m->button() != Qt::LeftButton) break;
        const QPoint p = m->position().toPoint();
        if (const Qt::Edges ed = edgesAt(p)) {
            if (h->startSystemResize(ed)) return true;
        } else if (inDragArea(p)) {
            if (h->startSystemMove()) return true;
        }
        break;
    }
    case QEvent::MouseButtonDblClick: {
        auto *m = static_cast<QMouseEvent *>(e);
        if (m->button() == Qt::LeftButton && !edgesAt(m->position().toPoint()) && inDragArea(m->position().toPoint())) {
            window_->isMaximized() ? window_->showNormal() : window_->showMaximized();
            return true;
        }
        break;
    }
    default:
        break;
    }
    return false;
}
