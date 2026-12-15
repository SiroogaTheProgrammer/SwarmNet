#pragma once
// Smooth, CPU-light animated liquid-glass primitives:
// - LiquidBackdrop: organic metaball/caustic fluid canvas behind all floating glass panels.
// - GlassStrip: floating rounded liquid-glass top bar.
// - LiquidTabBar / LiquidTabWidget: minimalist pill tab bar with smoothly gliding liquid capsule.
// All animations pause when hidden/minimised and snap cleanly when `theme::reducedMotion()` is on.

#include <QElapsedTimer>
#include <QImage>
#include <QPointF>
#include <QRectF>
#include <QTabBar>
#include <QTabWidget>
#include <QTimer>
#include <QWidget>

class LiquidBackdrop : public QWidget {
    Q_OBJECT
public:
    explicit LiquidBackdrop(QWidget *parent = nullptr);
    ~LiquidBackdrop() override;

    // Re-evaluate whether the liquid animation should run (call after toggling reduced motion).
    void syncMotionState();
    // Advance/render a single static frame (useful right after construction or resize).
    void renderStaticFrame();

protected:
    void paintEvent(QPaintEvent *e) override;
    void showEvent(QShowEvent *e) override;
    void hideEvent(QHideEvent *e) override;
    void resizeEvent(QResizeEvent *e) override;
    bool eventFilter(QObject *watched, QEvent *event) override;

private:
    void tick();
    void rebuildField();
    bool shouldAnimate() const;
    void updateTimerInterval();

    QTimer timer_;
    QElapsedTimer frameClock_;
    QElapsedTimer activeClock_;
    double phase_ = 1.35;              // deterministic initial phase for crisp first/static frames
    QPointF cursorTarget_{0.5, 0.45};  // normalised [0..1] window coordinates
    QPointF cursorSmooth_{0.5, 0.45};
    double cursorPresence_ = 0.0;      // 0..1 fade in/out for pointer-reactive liquid lobe
    bool pointerInside_ = false;
    QImage field_;                     // 144x88 smooth liquid field
    QImage glass_;                     // pre-blurred copy published to theme::setAmbientGlass()
};

// Floating rounded liquid-glass top strip container.
class GlassStrip : public QWidget {
    Q_OBJECT
public:
    explicit GlassStrip(QWidget *parent = nullptr);

protected:
    void paintEvent(QPaintEvent *e) override;
};

// Minimalist pill tab bar with a smoothly gliding frosted-mint active capsule.
class LiquidTabBar : public QTabBar {
    Q_OBJECT
public:
    explicit LiquidTabBar(QWidget *parent = nullptr);

protected:
    void paintEvent(QPaintEvent *e) override;
    void resizeEvent(QResizeEvent *e) override;
    void mouseMoveEvent(QMouseEvent *e) override;
    void leaveEvent(QEvent *e) override;
    void tabLayoutChange() override;

private:
    void syncTarget(bool animate);
    void stepAnim();

    QRectF pillRect_;
    bool pillInit_ = false;
    int hoverTab_ = -1;
    double hoverAlpha_ = 0.0;
    QRectF hoverRect_;
    QTimer animTimer_;
};

class LiquidTabWidget : public QTabWidget {
    Q_OBJECT
public:
    explicit LiquidTabWidget(QWidget *parent = nullptr);
};
