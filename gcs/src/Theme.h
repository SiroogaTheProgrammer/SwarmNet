#pragma once
// Minimalist liquid-glass theme: deep obsidian canvas with slow-drifting ambient liquid,
// translucent frosted-glass cards with generous rounded corners, crisp specular rim highlights,
// luminous seafoam mint for live/active states, cyan for measured data, amber for caution,
// and coral-signal for danger.
// Chakra Petch is the interface face; IBM Plex Mono is kept for the console and code only.

#include <QColor>
#include <QCursor>
#include <QFont>
#include <QIcon>
#include <QImage>
#include <QPointF>
#include <QString>
#include <QWidget>

class QStackedWidget;
class QPainter;
class QPainterPath;
class QPaintEvent;

namespace theme {
// Core palette
inline const QColor kVoid(0x0B, 0x0F, 0x14);           // deep obsidian floor, map floor
inline const QColor kPanel(0x13, 0x19, 0x22);          // frosted panel fallback surface
inline const QColor kPanelRaised(0x1B, 0x23, 0x30);    // raised surfaces, hover
inline const QColor kLine(0x28, 0x33, 0x42);           // quiet hairline dividers
inline const QColor kGridDot(0x27, 0x32, 0x40);        // subtle canvas & figure dots
inline const QColor kBone(0xF1, 0xF5, 0xF8);           // primary ink, own forces
inline const QColor kDim(0x88, 0x96, 0xA6);            // secondary labels
inline const QColor kAcid(0x80, 0xFA, 0xA8);           // seafoam mint: selection, commands, live
inline const QColor kSignal(0xF5, 0x6E, 0x42);         // hostile, danger, refusals
inline const QColor kWarn(0xFE, 0xC6, 0x46);           // degraded, unknown, caution zones
inline const QColor kCyan(0x52, 0xDF, 0xF0);           // measured data, secondary accents
inline const QColor kMintWash(0x80, 0xFA, 0xA8, 0x22); // soft mint glass tint

// Liquid-glass & 3D viewport design tokens (shared across UI chrome and Viewer3D)
inline constexpr double kRadiusPanel = 16.0;
inline constexpr double kRadiusCard = 14.0;
inline constexpr double kRadiusControl = 10.0;
inline constexpr double kRadiusSmall = 8.0;
inline constexpr double kRadiusPill = 999.0;

inline const QColor kCanvas = kVoid;
inline const QColor kSurface = kPanel;
inline const QColor kSurfaceRaised = kPanelRaised;
inline const QColor kAccent = kAcid;
inline const QColor kGlassTop(0x26, 0x33, 0x44, 126);
inline const QColor kGlassBottom(0x0E, 0x14, 0x1D, 174);
inline const QColor kGlassEdge(0xFF, 0xFF, 0xFF, 36);
inline const QColor kGlassHighlight(0xFF, 0xFF, 0xFF, 112);
inline const QColor kLiquidMint(0x6C, 0xF8, 0xAE);
inline const QColor kLiquidCyan(0x3C, 0xC6, 0xEC);
inline const QColor kLiquidIndigo(0x54, 0x6E, 0xD8);
inline const QColor kViewportBg(0x0D, 0x12, 0x19);
inline const QColor kViewportGrid(0x26, 0x32, 0x42);

// Semantic aliases used across the app
inline const QColor &kDeep = kVoid;
inline const QColor &kHull = kPanel;
inline const QColor &kHullRaised = kPanelRaised;
inline const QColor &kGraticule = kLine;
inline const QColor &kFriendly = kBone;
inline const QColor &kHostile = kSignal;
inline const QColor &kUnknown = kWarn;
inline const QColor &kNeutral = kAcid;

inline QColor alpha(QColor c, int a) {
    c.setAlpha(a);
    return c;
}

void loadFonts();
QFont ui(double pt, int weight = 400);    // the interface face (Chakra Petch)
QFont mono(double pt, int weight = 400);  // console and code (IBM Plex Mono)
QString styleSheet();

// Motion preference (disables liquid drift and UI transition animations when true)
bool reducedMotion();
void setReducedMotion(bool on);

// Display type: big caps in the interface face, sized by cap height in pixels (titles, clocks,
// big readouts). Returns the drawn width.
double drawDisplay(QPainter &p, QPointF topLeft, const QString &text, double capHeight, const QColor &color);
double displayWidth(const QString &text, double capHeight);
QFont displayFont(double capHeight);

// Panel shapes shared by painted views: clean continuous rounded rectangle.
// `cut` is kept for source compatibility with callers; panels now always use smooth rounded corners.
QPainterPath panelPath(const QRectF &r, double radius = kRadiusPanel, double cut = 0);
// Bracket corners around a rect ("[ ]" focus marks).
void drawBrackets(QPainter &p, const QRectF &r, const QColor &c, double len = 8, double width = 1.2);
// "LABEL · value" frosted pill chip as in the top strip; returns its width.
double drawChip(QPainter &p, QPointF topLeft, const QString &label, const QString &value,
                const QColor &valueColor, double height = 28);

// The SwarmNet mark: a delta (three drones in formation read as one arrowhead) on a rounded mint tile.
void drawMark(QPainter &p, const QRectF &tile);
QCursor bigArrow();      // large pointer for the whole app
QCursor mapCrosshair();  // large bracketed crosshair for the map

// Line icons, drawn on a 24-unit grid with a 1.5 px stroke (the rail, the map toolbar, panels).
enum class Icon {
    Home, Operations, Simulator, Testing, Code, Field, Design, Console, Menu, Pause, Play, Plus, Minus,
    Fit, Ruler, Layers, Expand, Clock, Eye, Radar, User, Spark, Check, Close
};
void drawIcon(QPainter &p, const QRectF &box, Icon icon, const QColor &color, double stroke = 1.5);
// A QIcon in bone, with the mint "on"/active state and a dim disabled state.
QIcon icon(Icon i, int px = 18);

// Frosted & liquid glass.
// Local overlay glass source (e.g. the operations map publishes a blurred copy of what it shows).
void setGlassSource(QWidget *source, const QImage &blurred);
// Window-wide ambient liquid backdrop source (published by LiquidBackdrop).
void setAmbientGlass(QWidget *source, const QImage &blurred, double phase,
                     const QPointF &pointerInSource, bool pointerActive);
// Current pointer position mapped into `self`'s local coordinates (or off-screen if inactive).
QPointF liquidPointer(const QWidget *self);
double liquidPhase();

// Fills `shape` (in `self`'s coordinates) as liquid glass (sampling the local overlay glass if
// overlapping, otherwise the ambient liquid backdrop) and draws its luminous specular rim.
void paintGlass(QPainter &p, QWidget *self, const QPainterPath &shape, bool edge = true, bool hovered = false);
// A cheap, good-looking blur: downscale, two box passes. `factor` is the downscale.
QImage blurred(const QImage &src, int factor = 6, int radius = 2);

// A label in display type (mission clock, big readouts).
class DisplayLabel : public QWidget {
public:
    explicit DisplayLabel(double capHeight, const QColor &color, QWidget *parent = nullptr);
    void setText(const QString &t);
    void setColor(const QColor &c) { color_ = c; update(); }
    QSize sizeHint() const override;

protected:
    void paintEvent(QPaintEvent *) override;

private:
    QString text_;
    double cap_;
    QColor color_;
};

// A QStackedWidget (or a QTabWidget's) normally takes the largest minimum size of all its pages,
// so one wide page stops the whole window from shrinking. This makes it size from the page shown.
void sizeToCurrentPage(QStackedWidget *stack);

}  // namespace theme
