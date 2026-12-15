#include "LiquidGlass.h"

#include "Theme.h"

#include <QApplication>
#include <QCursor>
#include <QEvent>
#include <QHideEvent>
#include <QLinearGradient>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QRadialGradient>
#include <QResizeEvent>
#include <QShowEvent>
#include <algorithm>
#include <cmath>

namespace {
constexpr int kFieldW = 144;
constexpr int kFieldH = 88;
constexpr int kActiveIntervalMs = 33;   // ~30 FPS while pointer is moving
constexpr int kIdleIntervalMs = 55;     // ~18 FPS during calm ambient drift
constexpr qint64 kActiveHoldMs = 1800;  // stay at 30 FPS for 1.8 s after pointer/focus activity

inline int clampByte(double v) {
    return std::clamp(int(v + 0.5), 0, 255);
}

QImage fastBlurSmall(const QImage &src, int radius) {
    if (src.isNull()) return {};
    const int w = src.width(), h = src.height();
    QImage tmp(w, h, QImage::Format_ARGB32_Premultiplied);
    QImage out(w, h, QImage::Format_ARGB32_Premultiplied);
    auto pass = [&](const QImage &in, QImage &dst, bool horizontal) {
        for (int y = 0; y < h; ++y) {
            QRgb *o = reinterpret_cast<QRgb *>(dst.scanLine(y));
            for (int x = 0; x < w; ++x) {
                int r = 0, g = 0, b = 0, n = 0;
                for (int k = -radius; k <= radius; ++k) {
                    const int xx = horizontal ? std::clamp(x + k, 0, w - 1) : x;
                    const int yy = horizontal ? y : std::clamp(y + k, 0, h - 1);
                    const QRgb c = reinterpret_cast<const QRgb *>(in.constScanLine(yy))[xx];
                    r += qRed(c);
                    g += qGreen(c);
                    b += qBlue(c);
                    ++n;
                }
                o[x] = qRgba(r / n, g / n, b / n, 255);
            }
        }
    };
    pass(src, tmp, true);
    pass(tmp, out, false);
    return out;
}
}  // namespace

// ================================================================ LiquidBackdrop
LiquidBackdrop::LiquidBackdrop(QWidget *parent)
    : QWidget(parent),
      field_(kFieldW, kFieldH, QImage::Format_ARGB32_Premultiplied) {
    setAttribute(Qt::WA_OpaquePaintEvent);
    connect(&timer_, &QTimer::timeout, this, &LiquidBackdrop::tick);
    if (qApp) qApp->installEventFilter(this);
    frameClock_.start();
    rebuildField();
}

LiquidBackdrop::~LiquidBackdrop() {
    timer_.stop();
    if (qApp) qApp->removeEventFilter(this);
}

bool LiquidBackdrop::shouldAnimate() const {
    if (theme::reducedMotion() || !isVisible()) return false;
    const QWidget *win = window();
    if (!win || !win->isVisible()) return false;
    if (win->windowState() & Qt::WindowMinimized) return false;
    return true;
}

void LiquidBackdrop::updateTimerInterval() {
    if (!shouldAnimate()) {
        timer_.stop();
        return;
    }
    const bool active = activeClock_.isValid() && activeClock_.elapsed() < kActiveHoldMs;
    const int want = active ? kActiveIntervalMs : kIdleIntervalMs;
    if (!timer_.isActive() || timer_.interval() != want) {
        timer_.start(want);
    }
}

void LiquidBackdrop::syncMotionState() {
    if (shouldAnimate()) {
        frameClock_.restart();
        updateTimerInterval();
    } else {
        timer_.stop();
        renderStaticFrame();
    }
}

void LiquidBackdrop::renderStaticFrame() {
    rebuildField();
    update();
}

void LiquidBackdrop::showEvent(QShowEvent *e) {
    QWidget::showEvent(e);
    syncMotionState();
}

void LiquidBackdrop::hideEvent(QHideEvent *e) {
    QWidget::hideEvent(e);
    timer_.stop();
}

void LiquidBackdrop::resizeEvent(QResizeEvent *e) {
    QWidget::resizeEvent(e);
    if (glass_.isNull()) rebuildField();
}

bool LiquidBackdrop::eventFilter(QObject *watched, QEvent *event) {
    const QEvent::Type t = event->type();
    if (t == QEvent::WindowStateChange && watched == window()) {
        syncMotionState();
        return false;
    }
    if (t == QEvent::MouseMove || t == QEvent::HoverMove) {
        const QWidget *win = window();
        if (win && win->isVisible() && width() > 0 && height() > 0) {
            const QPoint local = mapFromGlobal(QCursor::pos());
            const bool inside = rect().contains(local);
            pointerInside_ = inside;
            if (inside) {
                cursorTarget_ = QPointF(std::clamp(double(local.x()) / double(width()), 0.0, 1.0),
                                        std::clamp(double(local.y()) / double(height()), 0.0, 1.0));
                activeClock_.restart();
                updateTimerInterval();
            }
        }
    } else if (t == QEvent::FocusIn) {
        if (const auto *w = qobject_cast<const QWidget *>(watched)) {
            if (w->window() == window() && width() > 0 && height() > 0) {
                const QPoint p = w->mapTo(this, w->rect().center());
                if (rect().contains(p)) {
                    cursorTarget_ = QPointF(std::clamp(double(p.x()) / double(width()), 0.0, 1.0),
                                            std::clamp(double(p.y()) / double(height()), 0.0, 1.0));
                    pointerInside_ = true;
                    activeClock_.restart();
                    updateTimerInterval();
                }
            }
        }
    } else if (t == QEvent::Leave && watched == window()) {
        pointerInside_ = false;
    }
    return false;
}

void LiquidBackdrop::tick() {
    if (!shouldAnimate()) {
        timer_.stop();
        return;
    }
    const double dt = std::clamp(double(frameClock_.restart()) / 1000.0, 0.005, 0.06);
    phase_ += dt * 0.44;  // calm, organic fluid drift

    // Exponentially damp the cursor droplet so it glides like real liquid behind UI cards
    const double follow = 1.0 - std::exp(-dt * 5.2);
    cursorSmooth_ += (cursorTarget_ - cursorSmooth_) * follow;
    const double targetPresence = pointerInside_ ? 1.0 : 0.0;
    cursorPresence_ += (targetPresence - cursorPresence_) * (1.0 - std::exp(-dt * 3.0));

    rebuildField();
    updateTimerInterval();
    update();
}

void LiquidBackdrop::rebuildField() {
    const double t = phase_;

    struct Lobe {
        double x, y;
        double invR2;
        double r, g, b;
        double strength;
    };

    // Five drifting neutral smoked-pearl / liquid-mercury lobes + one whisper-cool pointer droplet.
    const Lobe lobes[6] = {
        // Liquid pearl-silver current (upper-left to upper-mid)
        {0.22 + 0.18 * std::sin(t * 0.55 + 0.3), 0.24 + 0.14 * std::cos(t * 0.41 + 0.8),
         1.0 / (0.29 * 0.29), 0.72, 0.75, 0.80, 0.50},
        // Smoked mist current (lower-right to center, tiny hint of cool slate)
        {0.78 + 0.16 * std::cos(t * 0.47 + 1.4), 0.72 + 0.15 * std::sin(t * 0.39 + 0.2),
         1.0 / (0.31 * 0.31), 0.54, 0.60, 0.70, 0.48},
        // Warm platinum-graphite bridge (drifting smoothly across the center gutters)
        {0.50 + 0.24 * std::sin(t * 0.33 + 2.4), 0.48 + 0.20 * std::cos(t * 0.51 + 1.1),
         1.0 / (0.34 * 0.34), 0.56, 0.57, 0.61, 0.46},
        // Deep charcoal-slate pool (bottom-left / mid-right counterbalance)
        {0.26 + 0.19 * std::cos(t * 0.36 + 3.9), 0.78 + 0.13 * std::sin(t * 0.44 + 2.2),
         1.0 / (0.33 * 0.33), 0.48, 0.50, 0.58, 0.44},
        // Soft alabaster-silver crest (top-right edge flow)
        {0.76 + 0.15 * std::sin(t * 0.61 + 4.7), 0.22 + 0.15 * std::cos(t * 0.37 + 3.1),
         1.0 / (0.26 * 0.26), 0.76, 0.78, 0.82, 0.38},
        // Soft pearl-silver reactive droplet flowing around hovered/focused UI elements
        {cursorSmooth_.x(), cursorSmooth_.y(),
         1.0 / (0.19 * 0.19), 0.82, 0.86, 0.92, 0.40 * cursorPresence_},
    };

    const double aspect = double(kFieldW) / double(kFieldH);
    const double baseR0 = theme::kVoid.red(), baseG0 = theme::kVoid.green(), baseB0 = theme::kVoid.blue();

    for (int py = 0; py < kFieldH; ++py) {
        QRgb *row = reinterpret_cast<QRgb *>(field_.scanLine(py));
        const double ny = (double(py) + 0.5) / double(kFieldH);
        const double vShade = 1.0 + 0.18 * (1.0 - ny);
        for (int px = 0; px < kFieldW; ++px) {
            const double nx = (double(px) + 0.5) / double(kFieldW);

            double pot = 0.0;
            double cr = 0.0, cg = 0.0, cb = 0.0;
            for (int i = 0; i < 6; ++i) {
                const double s = lobes[i].strength;
                if (s <= 0.001) continue;
                const double dx = (nx - lobes[i].x) * aspect;
                const double dy = (ny - lobes[i].y);
                const double d2 = dx * dx + dy * dy;
                const double k = s / (1.0 + d2 * lobes[i].invR2 * 2.3);
                const double w = k * k;
                pot += w;
                cr += w * lobes[i].r;
                cg += w * lobes[i].g;
                cb += w * lobes[i].b;
            }

            // Smooth fluid body + caustic interference + silky meniscus contour along lobe edges
            const double flow = 1.0 - std::exp(-pot * 2.35);
            const double caustic = 0.5 + 0.5 * std::sin(nx * 5.8 - ny * 3.4 - t * 0.85 + pot * 3.2);
            const double ridge = flow * (1.0 - flow * 0.65) * caustic;
            const double md = (pot - 0.56) / 0.14;
            const double meniscus = std::exp(-md * md) * (0.65 + 0.35 * caustic);

            const double invPot = pot > 1e-6 ? 1.0 / pot : 0.0;
            const double mr = cr * invPot;
            const double mg = cg * invPot;
            const double mb = cb * invPot;

            const double gain = 66.0 * flow + 30.0 * ridge + 18.0 * meniscus;
            const double r = baseR0 * vShade + mr * gain + 5.0 * meniscus;
            const double g = baseG0 * vShade + mg * gain + 9.0 * meniscus;
            const double b = baseB0 * vShade + mb * gain + 8.0 * meniscus;
            row[px] = qRgba(clampByte(r), clampByte(g), clampByte(b), 255);
        }
    }

    glass_ = fastBlurSmall(field_, 2);
    const QPointF ptrPx(cursorSmooth_.x() * width(), cursorSmooth_.y() * height());
    theme::setAmbientGlass(this, glass_, phase_, ptrPx, pointerInside_ && cursorPresence_ > 0.02);
}

void LiquidBackdrop::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::SmoothPixmapTransform, true);
    p.drawImage(rect(), field_);

    // Full-resolution translucent liquid caustic ribbons drifting softly in the gutters
    p.setRenderHint(QPainter::Antialiasing, true);
    const double w = width(), h = height();
    const double t = phase_;
    auto drawRibbon = [&](double yBase, double amp, double freq, double ph, const QColor &col, double penW) {
        QPainterPath ribbon;
        const int steps = 8;
        for (int i = 0; i <= steps; ++i) {
            const double u = double(i) / double(steps);
            const double x = -40.0 + u * (w + 80.0);
            const double y = h * yBase + std::sin(u * freq + t * 0.6 + ph) * h * amp
                             + std::cos(u * (freq * 0.6) - t * 0.45) * h * (amp * 0.45);
            if (i == 0) ribbon.moveTo(x, y);
            else {
                const double prevU = double(i - 1) / double(steps);
                const double midX = -40.0 + 0.5 * (u + prevU) * (w + 80.0);
                const QPointF prev = ribbon.currentPosition();
                ribbon.cubicTo(QPointF(midX, prev.y()), QPointF(midX, y), QPointF(x, y));
            }
        }
        QLinearGradient lg(0, 0, w, 0);
        lg.setColorAt(0.0, theme::alpha(col, 0));
        lg.setColorAt(0.28, theme::alpha(col, 28));
        lg.setColorAt(0.68, theme::alpha(col, 22));
        lg.setColorAt(1.0, theme::alpha(col, 0));
        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(QBrush(lg), penW, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.drawPath(ribbon);
    };
    drawRibbon(0.26, 0.09, 4.2, 0.4, theme::kLiquidMint, 50.0);
    drawRibbon(0.72, 0.10, 3.8, 2.3, theme::kLiquidCyan, 58.0);

    // Specular cursor ripple visible in the open channels between rounded glass cards
    if (cursorPresence_ > 0.02) {
        const QPointF c(cursorSmooth_.x() * w, cursorSmooth_.y() * h);
        const double rad = std::clamp(std::min(w, h) * 0.24, 130.0, 280.0);
        QRadialGradient rg(c, rad);
        rg.setColorAt(0.0, theme::alpha(theme::kLiquidMint, int(28 * cursorPresence_)));
        rg.setColorAt(0.45, theme::alpha(theme::kLiquidCyan, int(13 * cursorPresence_)));
        rg.setColorAt(1.0, QColor(0, 0, 0, 0));
        p.setPen(Qt::NoPen);
        p.setBrush(rg);
        p.drawEllipse(c, rad, rad);
    }
}

// ================================================================ GlassStrip
GlassStrip::GlassStrip(QWidget *parent) : QWidget(parent) {
    setAttribute(Qt::WA_TranslucentBackground);
}

void GlassStrip::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(6.5, 8.5, -14.5, -2.5);
    theme::paintGlass(p, this, theme::panelPath(r, theme::kRadiusCard));
}

// ================================================================ LiquidTabBar
LiquidTabBar::LiquidTabBar(QWidget *parent) : QTabBar(parent) {
    setDrawBase(false);
    setExpanding(false);
    setMouseTracking(true);
    setAttribute(Qt::WA_TranslucentBackground);
    animTimer_.setInterval(16);
    connect(&animTimer_, &QTimer::timeout, this, &LiquidTabBar::stepAnim);
    connect(this, &QTabBar::currentChanged, this, [this](int) { syncTarget(true); });
}

void LiquidTabBar::syncTarget(bool animate) {
    const int idx = currentIndex();
    if (idx < 0 || idx >= count()) return;
    const QRectF target = QRectF(tabRect(idx)).adjusted(0.5, 2.0, -0.5, -2.0);
    if (!pillInit_ || !animate || theme::reducedMotion()) {
        pillRect_ = target;
        pillInit_ = true;
        animTimer_.stop();
        update();
        return;
    }
    if (!animTimer_.isActive()) animTimer_.start();
}

void LiquidTabBar::resizeEvent(QResizeEvent *e) {
    QTabBar::resizeEvent(e);
    syncTarget(false);
}

void LiquidTabBar::tabLayoutChange() {
    QTabBar::tabLayoutChange();
    syncTarget(false);
}

void LiquidTabBar::mouseMoveEvent(QMouseEvent *e) {
    QTabBar::mouseMoveEvent(e);
    const int h = tabAt(e->position().toPoint());
    if (h != hoverTab_) {
        const bool wasNone = hoverTab_ < 0;
        hoverTab_ = h;
        setCursor(h >= 0 ? Qt::PointingHandCursor : Qt::ArrowCursor);
        if (h >= 0 && (wasNone || theme::reducedMotion())) {
            hoverRect_ = QRectF(tabRect(h)).adjusted(0.5, 2.0, -0.5, -2.0);
        }
        if (theme::reducedMotion()) {
            hoverAlpha_ = h >= 0 ? 1.0 : 0.0;
            update();
        } else if (!animTimer_.isActive()) {
            animTimer_.start();
        }
    }
}

void LiquidTabBar::leaveEvent(QEvent *e) {
    QTabBar::leaveEvent(e);
    if (hoverTab_ >= 0) {
        hoverTab_ = -1;
        setCursor(Qt::ArrowCursor);
        if (theme::reducedMotion()) {
            hoverAlpha_ = 0.0;
            update();
        } else if (!animTimer_.isActive()) {
            animTimer_.start();
        }
    }
}

void LiquidTabBar::stepAnim() {
    bool settled = true;
    auto easeRect = [&](QRectF &cur, const QRectF &dst, double k) {
        const double dx = dst.x() - cur.x();
        const double dy = dst.y() - cur.y();
        const double dw = dst.width() - cur.width();
        const double dh = dst.height() - cur.height();
        if (std::abs(dx) > 0.35 || std::abs(dy) > 0.35 || std::abs(dw) > 0.35 || std::abs(dh) > 0.35) {
            cur.setRect(cur.x() + dx * k, cur.y() + dy * k, cur.width() + dw * k, cur.height() + dh * k);
            settled = false;
        } else {
            cur = dst;
        }
    };

    const int idx = currentIndex();
    if (idx >= 0 && idx < count()) {
        const QRectF target = QRectF(tabRect(idx)).adjusted(0.5, 2.0, -0.5, -2.0);
        if (!pillInit_) {
            pillRect_ = target;
            pillInit_ = true;
        } else {
            easeRect(pillRect_, target, 0.26);
        }
    }

    const double wantHoverA = hoverTab_ >= 0 ? 1.0 : 0.0;
    const double da = wantHoverA - hoverAlpha_;
    if (std::abs(da) > 0.02) {
        hoverAlpha_ += da * 0.28;
        settled = false;
    } else {
        hoverAlpha_ = wantHoverA;
    }
    if (hoverTab_ >= 0 && hoverTab_ < count()) {
        const QRectF ht = QRectF(tabRect(hoverTab_)).adjusted(0.5, 2.0, -0.5, -2.0);
        easeRect(hoverRect_, ht, 0.30);
    }

    if (settled) animTimer_.stop();
    update();
}

void LiquidTabBar::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);

    // Smoothly gliding hover pill
    if (hoverAlpha_ > 0.01 && hoverTab_ != currentIndex() && hoverRect_.width() > 2.0) {
        p.setPen(QPen(QColor(255, 255, 255, int(28 * hoverAlpha_)), 1.0));
        p.setBrush(QColor(255, 255, 255, int(16 * hoverAlpha_)));
        p.drawRoundedRect(hoverRect_, 11.0, 11.0);
    }

    // Smoothly gliding active liquid-glass pill (neutral frosted pearl-white lift)
    const int cur = currentIndex();
    if (cur >= 0 && cur < count()) {
        if (!pillInit_) {
            pillRect_ = QRectF(tabRect(cur)).adjusted(0.5, 2.0, -0.5, -2.0);
            pillInit_ = true;
        }
        const QPainterPath pill = theme::panelPath(pillRect_, 11.0);
        QLinearGradient ag(pillRect_.topLeft(), pillRect_.bottomLeft());
        ag.setColorAt(0.0, QColor(255, 255, 255, 34));
        ag.setColorAt(1.0, QColor(255, 255, 255, 18));
        p.setPen(QPen(QColor(255, 255, 255, 58), 1.0));
        p.setBrush(ag);
        p.drawPath(pill);
        // Subtle specular top glint on active pill
        QLinearGradient gl(pillRect_.topLeft(), pillRect_.topRight());
        gl.setColorAt(0.0, QColor(255, 255, 255, 0));
        gl.setColorAt(0.5, QColor(255, 255, 255, 95));
        gl.setColorAt(1.0, QColor(255, 255, 255, 0));
        p.setPen(QPen(QBrush(gl), 1.0));
        p.drawLine(QPointF(pillRect_.left() + 10.0, pillRect_.top() + 0.6),
                   QPointF(pillRect_.right() - 10.0, pillRect_.top() + 0.6));
    }

    // Tab labels (calm modern Title Case via humanizeLabel)
    for (int i = 0; i < count(); ++i) {
        const QRectF r = QRectF(tabRect(i)).adjusted(0.5, 2.0, -0.5, -2.0);
        const bool sel = i == cur;
        const bool hov = i == hoverTab_;
        p.setFont(theme::ui(10.0, sel ? 600 : 500));
        p.setPen(sel ? theme::kBone : hov ? theme::kBone : theme::kDim);
        p.drawText(r, Qt::AlignCenter, theme::humanizeLabel(tabText(i)));
    }
}

// ================================================================ LiquidTabWidget
LiquidTabWidget::LiquidTabWidget(QWidget *parent) : QTabWidget(parent) {
    setTabBar(new LiquidTabBar(this));
}
