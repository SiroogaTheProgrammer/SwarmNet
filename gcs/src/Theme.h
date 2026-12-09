#pragma once
// Cyber-brutalist tactical theme: black void, bone-white own forces, one acid-lime accent for
// selection, commands and anything live, orange-red for hostile and danger, amber for degraded.
// One typeface (IBM Plex Mono), caps for labels; big numbers in a hand-made 5x7 dot matrix.

#include <QColor>
#include <QCursor>
#include <QFont>
#include <QString>
#include <QWidget>

class QStackedWidget;

namespace theme {
inline const QColor kVoid(0x05, 0x05, 0x05);        // window floor, map
inline const QColor kPanel(0x0C, 0x0C, 0x0C);       // plates
inline const QColor kPanelRaised(0x14, 0x14, 0x14); // plate headers
inline const QColor kLine(0x26, 0x26, 0x26);        // borders, rules
inline const QColor kGridDot(0x2E, 0x2E, 0x2C);     // map dots
inline const QColor kBone(0xE8, 0xE8, 0xE2);        // text, own forces
inline const QColor kDim(0x7A, 0x7A, 0x72);         // secondary text
inline const QColor kAcid(0x00, 0x99, 0x33);        // deep terminal green: selection, commands, live
inline const QColor kSignal(0xFF, 0x4F, 0x1A);      // hostile, danger, refusals
inline const QColor kWarn(0xFF, 0xB0, 0x20);        // degraded, unknown

// semantic aliases used across the app
inline const QColor &kDeep = kVoid;
inline const QColor &kHull = kPanel;
inline const QColor &kHullRaised = kPanelRaised;
inline const QColor &kGraticule = kLine;
inline const QColor &kFriendly = kBone;   // own forces
inline const QColor &kHostile = kSignal;
inline const QColor &kUnknown = kWarn;
inline const QColor &kNeutral = kAcid;    // healthy / live

void loadFonts();
QFont ui(double pt, int weight = 400);    // the interface face (IBM Plex Mono)
QFont mono(double pt, int weight = 400);  // same family; kept separate for intent
QString styleSheet();

// 5x7 dot-matrix text (digits, A-Z, : + - . % / _ and space). Returns the drawn width.
double drawDots(class QPainter &p, QPointF topLeft, const QString &text, double pitch, const QColor &on,
                const QColor &off = QColor(0, 0, 0, 0));
double dotsWidth(const QString &text, double pitch);

QCursor bigArrow();      // large pointer for the whole app
QCursor mapCrosshair();  // large bracketed crosshair for the map

// A label rendered in the dot matrix (mission clock, big readouts).
class DotLabel : public QWidget {
public:
    explicit DotLabel(double pitch, const QColor &color, QWidget *parent = nullptr);
    void setText(const QString &t);
    QSize sizeHint() const override;

protected:
    void paintEvent(class QPaintEvent *) override;

private:
    QString text_;
    double pitch_;
    QColor color_;
};
// A QStackedWidget (or a QTabWidget's) normally takes the largest minimum size of all its pages,
// so one wide page stops the whole window from shrinking. This makes it size from the page shown.
void sizeToCurrentPage(QStackedWidget *stack);

}  // namespace theme
