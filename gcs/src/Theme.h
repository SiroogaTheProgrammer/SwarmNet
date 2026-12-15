#pragma once
// Modern minimalist liquid-glass theme: neutral deep obsidian-graphite canvas with slow-drifting
// smoked-pearl / liquid-mercury fluid, frosted neutral-glass floating panels with generous
// rounded corners (18 px), calm Onest typography (Sentence/Title case), and Launch Blue reserved
// with restraint for primary actions, focus rings, and checkboxes only.
// IBM Plex Mono is kept for console and code only.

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
// Core modern neutral studio palette (minimal, calm, non-blue surfaces)
inline const QColor kVoid(0x0D, 0x0E, 0x11);           // deep neutral obsidian-graphite floor
inline const QColor kPanel(0x16, 0x18, 0x1D);          // neutral smoked-graphite glass surface
inline const QColor kPanelRaised(0x1F, 0x22, 0x29);    // lifted neutral hover surface
inline const QColor kLine(0x2B, 0x2F, 0x38);           // quiet neutral hairline dividers
inline const QColor kGridDot(0x2E, 0x32, 0x3C);        // subtle canvas & figure dots
inline const QColor kBone(0xF2, 0xF3, 0xF5);           // crisp neutral off-white ink
inline const QColor kDim(0x8D, 0x92, 0x9E);            // neutral secondary slate-grey
inline const QColor kAcid(0x4B, 0x85, 0xF5);           // restrained Launch Blue (primary actions/focus only)
inline const QColor kSuccess(0x34, 0xC7, 0x84);        // calm emerald: healthy, verified, feasible
inline const QColor kSignal(0xF0, 0x64, 0x5A);         // refined coral-red: danger, errors
inline const QColor kWarn(0xF2, 0xB2, 0x49);           // warm amber: caution, degraded
inline const QColor kCyan(0x7A, 0xC4, 0xE8);           // calm muted sky: secondary chart/data series
inline const QColor kMintWash(0xFF, 0xFF, 0xFF, 0x18); // neutral frosted tint behind selected items

// Liquid-glass & 3D viewport design tokens (shared across UI chrome and Viewer3D)
inline constexpr double kRadiusPanel = 18.0;
inline constexpr double kRadiusCard = 14.0;
inline constexpr double kRadiusControl = 10.0;
inline constexpr double kRadiusSmall = 8.0;
inline constexpr double kRadiusPill = 999.0;

inline const QColor kCanvas = kVoid;
inline const QColor kSurface = kPanel;
inline const QColor kSurfaceRaised = kPanelRaised;
inline const QColor kAccent = kAcid;
inline const QColor kBrandDeep(0x2A, 0x5E, 0xD8);      // Launch Blue CTA anchor
inline const QColor kGlassTop(0x2A, 0x2D, 0x34, 122);  // neutral smoked-glass frost
inline const QColor kGlassBottom(0x12, 0x14, 0x18, 178);
inline const QColor kGlassEdge(0xFF, 0xFF, 0xFF, 32);
inline const QColor kGlassHighlight(0xFF, 0xFF, 0xFF, 110);
inline const QColor kPillTop(0x25, 0x28, 0x2F, 218);   // neutral smoked-glass floating pills
inline const QColor kPillBottom(0x15, 0x17, 0x1C, 234);
inline const QColor kPillEdge(0xFF, 0xFF, 0xFF, 32);
inline const QColor kLiquidMint(0xC8, 0xD0, 0xDC);     // liquid pearl-silver sheen (alias kept)
inline const QColor kLiquidCyan(0x98, 0xA8, 0xC2);     // soft smoked-mist liquid current
inline const QColor kLiquidIndigo(0x6E, 0x76, 0x8A);   // deep graphite-slate depth pool
inline const QColor kViewportBg(0x10, 0x11, 0x15);     // neutral studio dark grey for 3D CAD
inline const QColor kViewportGrid(0x28, 0x2B, 0x33);   // neutral studio ground grid

// Semantic aliases used across the app
inline const QColor &kDeep = kVoid;
inline const QColor &kHull = kPanel;
inline const QColor &kHullRaised = kPanelRaised;
inline const QColor &kGraticule = kLine;
inline const QColor &kFriendly = kBone;
inline const QColor &kHostile = kSignal;
inline const QColor &kUnknown = kWarn;
inline const QColor &kNeutral = kSuccess;

inline QColor alpha(QColor c, int a) {
    c.setAlpha(a);
    return c;
}

void loadFonts();
QFont ui(double pt, int weight = 400);    // modern interface face (Onest)
QFont mono(double pt, int weight = 400);  // console and code (IBM Plex Mono)
QString styleSheet();

// Converts legacy all-caps headings/tabs into calm Title Case while preserving acronyms (3D, CAD, AI, etc.).
QString humanizeLabel(const QString &text);

// Motion preference (disables liquid drift and UI transition animations when true)
bool reducedMotion();
void setReducedMotion(bool on);

// Display type: clean semibold headings in Onest, sized by cap height in pixels. Returns drawn width.
double drawDisplay(QPainter &p, QPointF topLeft, const QString &text, double capHeight, const QColor &color);
double displayWidth(const QString &text, double capHeight);
QFont displayFont(double capHeight);

// Panel shapes shared by painted views: clean continuous rounded rectangle.
// `cut` is kept for source compatibility with callers; panels always use smooth rounded corners.
QPainterPath panelPath(const QRectF &r, double radius = kRadiusPanel, double cut = 0);
// Bracket corners around a rect ("[ ]" focus marks).
void drawBrackets(QPainter &p, const QRectF &r, const QColor &c, double len = 8, double width = 1.2);
// "Label · value" frosted pill chip as in the top strip; returns its width.
double drawChip(QPainter &p, QPointF topLeft, const QString &label, const QString &value,
                const QColor &valueColor, double height = 28);

// The SwarmNet mark: a crisp white delta on a clean smoked-graphite rounded app-icon tile.
void drawMark(QPainter &p, const QRectF &tile);
QCursor bigArrow();      // large pointer for the whole app
QCursor mapCrosshair();  // large bracketed crosshair for the map

// Line icons, drawn on a 24-unit grid with a 1.5 px stroke (the rail, the map toolbar, panels).
enum class Icon {
    Home, Operations, Simulator, Testing, Code, Field, Design, Console, Menu, Pause, Play, Plus, Minus,
    Fit, Ruler, Layers, Expand, Clock, Eye, Radar, User, Spark, Check, Close
};
void drawIcon(QPainter &p, const QRectF &box, Icon icon, const QColor &color, double stroke = 1.5);
// A QIcon in bone, with a subtle active state and dim disabled state.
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

// Paints a floating frosted capsule (used by top-bar chips and floating 3D CAD tool pills).
void paintPill(QPainter &p, const QRectF &r, double radius = kRadiusCard);

// Paints an anti-aliased rounded corner frame and subtle glass bezel over an opaque 3D viewport.
void paintViewportFrame(QPainter &p, const QRectF &r, double radius = kRadiusCard,
                        const QColor &surround = kPanel);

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
