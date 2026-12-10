#pragma once
// Operations-console theme: charcoal floor, slightly lifted panels with 4 px corners, mint for
// selection, commands and anything live, amber for degraded/caution, signal orange for hostile and
// danger, cyan for measured data (paths, rulers, second chart series).
// Chakra Petch is the interface face (caps for short labels, as on instrument panels); IBM Plex
// Mono is kept for the console and code only. Panels can carry a cut (chamfered) corner and
// bracket corners mark focus and the map's controls.

#include <QColor>
#include <QCursor>
#include <QFont>
#include <QIcon>
#include <QImage>
#include <QString>
#include <QWidget>

class QStackedWidget;
class QPainter;
class QPainterPath;
class QPaintEvent;

namespace theme {
inline const QColor kVoid(0x11, 0x13, 0x15);        // window floor, map
inline const QColor kPanel(0x19, 0x1C, 0x1F);       // panels
inline const QColor kPanelRaised(0x22, 0x26, 0x2A); // panel headers, hover
inline const QColor kLine(0x2D, 0x32, 0x37);        // borders, rules
inline const QColor kGridDot(0x2C, 0x31, 0x36);     // map and floor dots
inline const QColor kBone(0xEE, 0xF1, 0xEF);        // text, own forces
inline const QColor kDim(0x85, 0x8C, 0x92);         // secondary text
inline const QColor kAcid(0x87, 0xFA, 0x9C);        // mint: selection, commands, live
inline const QColor kSignal(0xF2, 0x69, 0x2E);      // hostile, danger, refusals
inline const QColor kWarn(0xFE, 0xC1, 0x33);        // degraded, unknown, caution zones
inline const QColor kCyan(0x5C, 0xE1, 0xE6);        // measured data: paths, rulers, 2nd series
inline const QColor kMintWash(0x87, 0xFA, 0x9C, 0x1F); // mint tint behind selected things

// semantic aliases used across the app
inline const QColor &kDeep = kVoid;
inline const QColor &kHull = kPanel;
inline const QColor &kHullRaised = kPanelRaised;
inline const QColor &kGraticule = kLine;
inline const QColor &kFriendly = kBone;   // own forces
inline const QColor &kHostile = kSignal;
inline const QColor &kUnknown = kWarn;
inline const QColor &kNeutral = kAcid;    // healthy / live

inline QColor alpha(QColor c, int a) {
    c.setAlpha(a);
    return c;
}

void loadFonts();
QFont ui(double pt, int weight = 400);    // the interface face (Chakra Petch)
QFont mono(double pt, int weight = 400);  // console and code (IBM Plex Mono)
QString styleSheet();

// Display type: big caps in the interface face, sized by cap height in pixels (titles, clocks,
// big readouts). Returns the drawn width.
double drawDisplay(QPainter &p, QPointF topLeft, const QString &text, double capHeight, const QColor &color);
double displayWidth(const QString &text, double capHeight);
QFont displayFont(double capHeight);

// Panel shapes shared by the painted views.
// A rounded panel with an optional cut top-right corner (the chamfer of the reference plates).
QPainterPath panelPath(const QRectF &r, double radius = 4, double cut = 0);
// Bracket corners around a rect ("[ ]" focus marks).
void drawBrackets(QPainter &p, const QRectF &r, const QColor &c, double len = 8, double width = 1.2);
// "LABEL | value" chip as in the top strip of the reference; returns its width.
double drawChip(QPainter &p, QPointF topLeft, const QString &label, const QString &value,
                const QColor &valueColor, double height = 26);

// The SwarmNet mark: a delta (three drones in formation read as one arrowhead) on a mint tile.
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

// Frosted glass. One widget (the operations map) publishes a blurred copy of what it shows;
// panels floating over it draw that copy under a translucent tint, so the map shows through.
void setGlassSource(QWidget *source, const QImage &blurred);
// Fills `shape` (in `self`'s coordinates) as glass and draws its hairline edge. Where no glass
// source lies under `self`, the fill is the plain panel colour.
void paintGlass(QPainter &p, QWidget *self, const QPainterPath &shape, bool edge = true);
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
