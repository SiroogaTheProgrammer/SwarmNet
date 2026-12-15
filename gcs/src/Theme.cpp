#include "Theme.h"

#include <QFile>
#include <QFontDatabase>
#include <QFontMetricsF>
#include <cmath>
#include <algorithm>
#include <QHash>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QSet>
#include <QStackedWidget>
#include <QPointer>
#include <QConicalGradient>
#include <QLinearGradient>
#include <QRadialGradient>

namespace theme {

static QString g_mono = QStringLiteral("DejaVu Sans Mono");
static QString g_ui = QStringLiteral("DejaVu Sans");
static bool g_reducedMotion = false;

bool reducedMotion() { return g_reducedMotion; }
void setReducedMotion(bool on) { g_reducedMotion = on; }

void loadFonts() {
    for (const char *f : {":/fonts/IBMPlexMono-Regular.ttf", ":/fonts/IBMPlexMono-Medium.ttf"}) {
        const int id = QFontDatabase::addApplicationFont(QString::fromLatin1(f));
        if (id >= 0) g_mono = QFontDatabase::applicationFontFamilies(id).value(0, g_mono);
    }
    for (const char *f : {":/fonts/Onest-Regular.ttf", ":/fonts/Onest-Medium.ttf", ":/fonts/Onest-SemiBold.ttf"}) {
        const int id = QFontDatabase::addApplicationFont(QString::fromLatin1(f));
        if (id >= 0) g_ui = QFontDatabase::applicationFontFamilies(id).value(0, g_ui);
    }
}

QFont mono(double pt, int weight) {
    QFont f(g_mono);
    f.setPointSizeF(pt);
    f.setWeight(QFont::Weight(weight));
    f.setStyleHint(QFont::Monospace);
    return f;
}

QFont ui(double pt, int weight) {
    QFont f(g_ui);
    f.setPointSizeF(pt);
    f.setWeight(QFont::Weight(weight));
    f.setStyleHint(QFont::SansSerif);
    f.setHintingPreference(QFont::PreferNoHinting);
    return f;
}

QString styleSheet() {
    QFile f(QStringLiteral(":/theme.qss"));
    if (!f.open(QIODevice::ReadOnly)) return {};
    QString qss = QString::fromUtf8(f.readAll());
    qss.replace(QStringLiteral("@mono"), g_mono);
    qss.replace(QStringLiteral("@ui"), g_ui);
    return qss;
}

QString humanizeLabel(const QString &text) {
    if (text.isEmpty()) return text;
    bool hasUpper = false, hasLower = false;
    for (const QChar ch : text) {
        if (ch.isUpper()) hasUpper = true;
        else if (ch.isLower()) hasLower = true;
    }
    if (!hasUpper || hasLower) return text;  // already calm mixed case

    static const QSet<QString> kAcronyms = {
        QStringLiteral("3D"), QStringLiteral("CAD"), QStringLiteral("AI"), QStringLiteral("VLM"),
        QStringLiteral("CG"), QStringLiteral("NP"), QStringLiteral("MAC"), QStringLiteral("UAV"),
        QStringLiteral("STL"), QStringLiteral("OBJ"), QStringLiteral("STEP"), QStringLiteral("PX4"),
        QStringLiteral("GPS"), QStringLiteral("EO"), QStringLiteral("RF"), QStringLiteral("ID"),
        QStringLiteral("UI"), QStringLiteral("RTB"), QStringLiteral("BOM"), QStringLiteral("AR"),
        QStringLiteral("CL"), QStringLiteral("CD"), QStringLiteral("OP"), QStringLiteral("TWX"),
        QStringLiteral("STX"), QStringLiteral("FLX"), QStringLiteral("FWX"), QStringLiteral("QPX"),
        QStringLiteral("ISO"), QStringLiteral("OK"), QStringLiteral("OFF"), QStringLiteral("ON"),
    };

    QString out;
    out.reserve(text.size());
    qsizetype i = 0;
    const qsizetype n = text.size();
    while (i < n) {
        if (!text[i].isLetterOrNumber()) {
            out.append(text[i++]);
            continue;
        }
        const qsizetype start = i;
        while (i < n && text[i].isLetterOrNumber()) ++i;
        const QString word = text.mid(start, i - start);
        if (kAcronyms.contains(word)) {
            out.append(word);
        } else {
            out.append(word[0].toUpper());
            out.append(word.mid(1).toLower());
        }
    }
    return out;
}

// ---------------------------------------------------------------- display type
QFont displayFont(double capHeight) {
    QFont f(g_ui);
    f.setPixelSize(std::max(10, int(std::lround(capHeight / 0.72))));  // Onest caps are ~0.72 em
    f.setWeight(QFont::DemiBold);
    f.setLetterSpacing(QFont::PercentageSpacing, 98.5);
    f.setHintingPreference(QFont::PreferNoHinting);
    return f;
}

double displayWidth(const QString &text, double capHeight) {
    return QFontMetricsF(displayFont(capHeight)).horizontalAdvance(humanizeLabel(text));
}

double drawDisplay(QPainter &p, QPointF tl, const QString &text, double capHeight, const QColor &color) {
    p.save();
    const QString shown = humanizeLabel(text);
    const QFont f = displayFont(capHeight);
    p.setFont(f);
    p.setPen(color);
    const QFontMetricsF fm(f);
    p.drawText(QPointF(tl.x(), tl.y() + fm.capHeight()), shown);
    p.restore();
    return fm.horizontalAdvance(shown);
}

DisplayLabel::DisplayLabel(double capHeight, const QColor &color, QWidget *parent)
    : QWidget(parent), cap_(capHeight), color_(color) {
    setAttribute(Qt::WA_TranslucentBackground);
}

void DisplayLabel::setText(const QString &t) {
    if (t == text_) return;
    text_ = t;
    updateGeometry();
    update();
}

QSize DisplayLabel::sizeHint() const {
    const QFontMetricsF fm(displayFont(cap_));
    return {int(displayWidth(text_, cap_)) + 6, int(fm.capHeight()) + 8};
}

void DisplayLabel::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QFontMetricsF fm(displayFont(cap_));
    drawDisplay(p, QPointF(2, (height() - fm.capHeight()) / 2), text_, cap_, color_);
}

// ---------------------------------------------------------------- mark
void drawMark(QPainter &p, const QRectF &tile) {
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    const QPainterPath sq = panelPath(tile, tile.width() * 0.28);
    QLinearGradient bg(tile.topLeft(), tile.bottomRight());
    bg.setColorAt(0.0, QColor(0x28, 0x2B, 0x33));
    bg.setColorAt(1.0, QColor(0x16, 0x18, 0x1E));
    p.setPen(QPen(QColor(255, 255, 255, 48), 1.0));
    p.setBrush(bg);
    p.drawPath(sq);
    const double s = tile.width() / 52.0;
    const QPointF c = tile.center() + QPointF(0, 2 * s);
    QPolygonF mark;
    mark << c + QPointF(0, -14 * s) << c + QPointF(12.5 * s, 9.5 * s) << c + QPointF(0, 3.8 * s) << c + QPointF(-12.5 * s, 9.5 * s);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(Qt::white, std::max(1.6, 2.5 * s), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPolygon(mark);
    p.restore();
}

// ---------------------------------------------------------------- panel shapes
QPainterPath panelPath(const QRectF &r, double radius, double cut) {
    (void)cut;
    QPainterPath path;
    const double k = std::clamp(radius, 0.0, std::min(r.width(), r.height()) * 0.5);
    path.addRoundedRect(r, k, k);
    return path;
}

void drawBrackets(QPainter &p, const QRectF &r, const QColor &c, double len, double width) {
    p.save();
    p.setPen(QPen(c, width, Qt::SolidLine, Qt::SquareCap));
    p.setBrush(Qt::NoBrush);
    for (int sx : {0, 1})
        for (int sy : {0, 1}) {
            const QPointF k(sx ? r.right() : r.left(), sy ? r.bottom() : r.top());
            const double dx = sx ? -len : len, dy = sy ? -len : len;
            p.drawLine(k, k + QPointF(dx, 0));
            p.drawLine(k, k + QPointF(0, dy));
        }
    p.restore();
}

double drawChip(QPainter &p, QPointF tl, const QString &label, const QString &value, const QColor &valueColor,
                double height) {
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    const QString lbl = humanizeLabel(label);
    const QFont lf = ui(8.8, 500), vf = ui(9.2, 500);
    const QFontMetricsF lm(lf), vm(vf);
    const double pad = 12, gap = 8;
    const double lw = lm.horizontalAdvance(lbl), vw = vm.horizontalAdvance(value);
    const double w = pad + lw + gap + 1 + gap + vw + pad;
    const QRectF r(tl, QSizeF(w, height));
    paintPill(p, r, height * 0.5);
    p.setFont(lf);
    p.setPen(kDim);
    p.drawText(QRectF(r.left() + pad, r.top(), lw + 1, height), Qt::AlignVCenter | Qt::AlignLeft, lbl);
    const double sx = r.left() + pad + lw + gap;
    p.setPen(QPen(QColor(255, 255, 255, 22), 1));
    p.drawLine(QPointF(sx, r.top() + 7), QPointF(sx, r.bottom() - 7));
    p.setFont(vf);
    p.setPen(valueColor);
    p.drawText(QRectF(sx + gap + 1, r.top(), vw + 2, height), Qt::AlignVCenter | Qt::AlignLeft, value);
    p.restore();
    return w;
}

void sizeToCurrentPage(QStackedWidget *stack) {
    if (!stack) return;
    auto apply = [stack](int current) {
        for (int i = 0; i < stack->count(); ++i) {
            const auto p = i == current ? QSizePolicy::Preferred : QSizePolicy::Ignored;  // Ignored: no minimum
            stack->widget(i)->setSizePolicy(p, p);
        }
        stack->updateGeometry();
    };
    QObject::connect(stack, &QStackedWidget::currentChanged, stack, apply);
    apply(stack->currentIndex());
}

// ---------------------------------------------------------------- cursors
QCursor bigArrow() { return QCursor(Qt::ArrowCursor); }

QCursor mapCrosshair() { return QCursor(Qt::CrossCursor); }

}  // namespace theme

// ---------------------------------------------------------------- icons
namespace theme {
void drawIcon(QPainter &p, const QRectF &box, Icon icon, const QColor &color, double stroke) {
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    p.translate(box.topLeft());
    const double s = std::min(box.width(), box.height()) / 24.0;
    p.translate((box.width() - 24 * s) / 2, (box.height() - 24 * s) / 2);
    p.scale(s, s);
    QPen pen(color, stroke / s, Qt::SolidLine, Qt::SquareCap, Qt::MiterJoin);
    p.setPen(pen);
    p.setBrush(Qt::NoBrush);
    auto line = [&](double x0, double y0, double x1, double y1) { p.drawLine(QPointF(x0, y0), QPointF(x1, y1)); };
    auto poly = [&](std::initializer_list<QPointF> pts, bool closed) {
        QPolygonF pg(pts);
        if (closed) p.drawPolygon(pg);
        else p.drawPolyline(pg);
    };
    auto dot = [&](double x, double y, double r) {
        p.save();
        p.setPen(Qt::NoPen);
        p.setBrush(color);
        p.drawEllipse(QPointF(x, y), r, r);
        p.restore();
    };
    switch (icon) {
    case Icon::Home:
        poly({{4, 11}, {12, 4}, {20, 11}}, false);
        poly({{6, 10}, {6, 20}, {18, 20}, {18, 10}}, false);
        p.drawRect(QRectF(10, 14, 4, 6));
        break;
    case Icon::Operations:  // a reticle
        p.drawEllipse(QPointF(12, 12), 7, 7);
        line(12, 2, 12, 7); line(12, 17, 12, 22); line(2, 12, 7, 12); line(17, 12, 22, 12);
        dot(12, 12, 1.4);
        break;
    case Icon::Simulator:  // a cube in wireframe
        poly({{12, 3}, {20, 7.5}, {20, 16.5}, {12, 21}, {4, 16.5}, {4, 7.5}}, true);
        poly({{4, 7.5}, {12, 12}, {20, 7.5}}, false);
        line(12, 12, 12, 21);
        break;
    case Icon::Testing:  // a check in a square with a cut corner
        poly({{4, 4}, {15, 4}, {20, 9}, {20, 20}, {4, 20}}, true);
        poly({{8, 12.5}, {11, 15.5}, {16.5, 9.5}}, false);
        break;
    case Icon::Code:
        poly({{8, 6}, {3, 12}, {8, 18}}, false);
        poly({{16, 6}, {21, 12}, {16, 18}}, false);
        line(13.5, 4.5, 10.5, 19.5);
        break;
    case Icon::Field:  // a mast with radio arcs
        line(12, 10, 12, 21); line(8, 21, 16, 21);
        dot(12, 9, 1.6);
        p.drawArc(QRectF(7.5, 4.5, 9, 9), 30 * 16, 120 * 16);
        p.drawArc(QRectF(4, 1, 16, 16), 35 * 16, 110 * 16);
        break;
    case Icon::Design:  // a flying wing in plan view
        poly({{12, 4}, {21, 15}, {17, 16}, {12, 13}, {7, 16}, {3, 15}}, true);
        line(12, 13, 12, 20);
        break;
    case Icon::Console:
        p.drawRect(QRectF(3, 5, 18, 14));
        poly({{7, 9.5}, {10, 12}, {7, 14.5}}, false);
        line(12, 15, 16, 15);
        break;
    case Icon::Menu:
        line(4, 7, 20, 7); line(4, 12, 20, 12); line(4, 17, 14, 17);
        break;
    case Icon::Pause:
        line(9, 6, 9, 18); line(15, 6, 15, 18);
        break;
    case Icon::Play:
        poly({{8, 5}, {19, 12}, {8, 19}}, true);
        break;
    case Icon::Plus:
        line(12, 5, 12, 19); line(5, 12, 19, 12);
        break;
    case Icon::Minus:
        line(5, 12, 19, 12);
        break;
    case Icon::Fit:  // four corner brackets
        poly({{4, 9}, {4, 4}, {9, 4}}, false); poly({{15, 4}, {20, 4}, {20, 9}}, false);
        poly({{20, 15}, {20, 20}, {15, 20}}, false); poly({{9, 20}, {4, 20}, {4, 15}}, false);
        p.drawRect(QRectF(9, 9, 6, 6));
        break;
    case Icon::Ruler:
        poly({{3, 16}, {16, 3}, {21, 8}, {8, 21}}, true);
        line(7, 12, 9, 14); line(10, 9, 12, 11); line(13, 6, 15, 8);
        break;
    case Icon::Layers:
        poly({{12, 4}, {21, 9}, {12, 14}, {3, 9}}, true);
        poly({{3, 13}, {12, 18}, {21, 13}}, false);
        break;
    case Icon::Expand:  // the ↗ of the reference panels
        line(7, 17, 17, 7); poly({{9, 7}, {17, 7}, {17, 15}}, false);
        break;
    case Icon::Clock:
        p.drawEllipse(QPointF(12, 12), 8, 8);
        poly({{12, 7.5}, {12, 12}, {15.5, 14}}, false);
        break;
    case Icon::Eye:
        p.drawPath([] { QPainterPath e; e.moveTo(3, 12); e.quadTo(12, 3, 21, 12); e.quadTo(12, 21, 3, 12); return e; }());
        p.drawEllipse(QPointF(12, 12), 2.8, 2.8);
        break;
    case Icon::Radar:
        p.drawEllipse(QPointF(12, 12), 8.5, 8.5);
        p.drawEllipse(QPointF(12, 12), 4, 4);
        line(12, 12, 18, 6);
        break;
    case Icon::User:
        p.drawEllipse(QPointF(12, 8.5), 3.5, 3.5);
        p.drawPath([] { QPainterPath u; u.moveTo(5, 20); u.quadTo(5, 14, 12, 14); u.quadTo(19, 14, 19, 20); return u; }());
        break;
    case Icon::Spark:  // the assistant: a four-point star
        p.drawPath([] {
            QPainterPath s;
            s.moveTo(12, 3); s.quadTo(13, 11, 21, 12); s.quadTo(13, 13, 12, 21);
            s.quadTo(11, 13, 3, 12); s.quadTo(11, 11, 12, 3);
            return s;
        }());
        break;
    case Icon::Check:
        poly({{5, 12.5}, {10, 17.5}, {19, 7}}, false);
        break;
    case Icon::Close:
        line(6, 6, 18, 18); line(18, 6, 6, 18);
        break;
    }
    p.restore();
}

QIcon icon(Icon i, int px) {
    QIcon out;
    const qreal dpr = 2.0;  // crisp on HiDPI; Qt scales down on 1x screens
    auto make = [&](const QColor &c) {
        QPixmap pm(QSize(px, px) * dpr);
        pm.setDevicePixelRatio(dpr);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        drawIcon(p, QRectF(0, 0, px, px), i, c);
        return pm;
    };
    out.addPixmap(make(kBone), QIcon::Normal, QIcon::Off);
    out.addPixmap(make(kAcid), QIcon::Normal, QIcon::On);
    out.addPixmap(make(kAcid), QIcon::Active, QIcon::Off);
    out.addPixmap(make(kAcid), QIcon::Active, QIcon::On);
    out.addPixmap(make(QColor(0x4A, 0x50, 0x56)), QIcon::Disabled, QIcon::Off);
    return out;
}

// ---------------------------------------------------------------- glass
static QPointer<QWidget> g_glassSource;
static QImage g_glass;
static QPointer<QWidget> g_ambientSource;
static QImage g_ambient;
static double g_liquidPhase = 1.35;
static QPointF g_pointerInAmbient(-1e6, -1e6);
static bool g_pointerActive = false;

void setGlassSource(QWidget *source, const QImage &img) {
    g_glassSource = source;
    g_glass = img;
}

void setAmbientGlass(QWidget *source, const QImage &img, double phase,
                     const QPointF &pointerInSource, bool pointerActive) {
    g_ambientSource = source;
    g_ambient = img;
    g_liquidPhase = phase;
    g_pointerInAmbient = pointerInSource;
    g_pointerActive = pointerActive;
}

QPointF liquidPointer(const QWidget *self) {
    if (!g_pointerActive || !self) return QPointF(-1e6, -1e6);
    const QWidget *amb = g_ambientSource.data();
    if (!amb || amb->window() != self->window()) return QPointF(-1e6, -1e6);
    const QPoint off = amb->mapTo(amb->window(), QPoint()) - self->mapTo(self->window(), QPoint());
    return g_pointerInAmbient + QPointF(off);
}

double liquidPhase() { return g_liquidPhase; }

void paintGlass(QPainter &p, QWidget *self, const QPainterPath &shape, bool edge, bool hovered) {
    p.save();
    p.setRenderHint(QPainter::Antialiasing);

    // Prefer the local overlay glass source (e.g. Operations Map) only when `self` actually overlaps it.
    QWidget *localSrc = g_glassSource.data();
    bool useLocal = false;
    if (localSrc && self && !g_glass.isNull() && localSrc->isVisible() && localSrc->window() == self->window() && localSrc != self) {
        const QPoint selfInWin = self->mapTo(self->window(), QPoint());
        const QPoint srcInWin = localSrc->mapTo(localSrc->window(), QPoint());
        const QRect selfRect(selfInWin, self->size());
        const QRect srcRect(srcInWin, localSrc->size());
        useLocal = selfRect.intersects(srcRect);
    }

    QWidget *ambSrc = g_ambientSource.data();
    const bool useAmbient = !useLocal && ambSrc && self && !g_ambient.isNull() && ambSrc->isVisible()
                            && ambSrc->window() == self->window();

    const QRectF b = shape.boundingRect();
    if (useLocal || useAmbient) {
        QWidget *src = useLocal ? localSrc : ambSrc;
        const QImage &img = useLocal ? g_glass : g_ambient;
        const QPoint off = src->mapTo(src->window(), QPoint()) - self->mapTo(self->window(), QPoint());
        // Tiny optical refraction offset on ambient liquid gives a curved-lens glass feel
        const QPointF refract = useAmbient ? QPointF(2.5 * std::sin(g_liquidPhase * 0.7), -2.0) : QPointF(0, 0);
        p.save();
        p.setClipPath(shape, Qt::IntersectClip);
        p.setRenderHint(QPainter::SmoothPixmapTransform);
        p.drawImage(QRectF(QPointF(off) + refract, QSizeF(src->size())), img);

        // Neutral smoked-glass frost: airy top, grounded obsidian base
        QLinearGradient g(b.topLeft(), b.bottomLeft());
        g.setColorAt(0.0, hovered ? QColor(0x32, 0x35, 0x3D, 136) : kGlassTop);
        g.setColorAt(0.45, QColor(0x19, 0x1B, 0x20, useLocal ? 150 : 164));
        g.setColorAt(1.0, kGlassBottom);
        p.fillPath(shape, g);

        // Subtle neutral pearl-silver pointer sheen passing across the glass surface
        const QPointF ptr = liquidPointer(self);
        if (ptr.x() > -1e5) {
            const double rad = std::clamp(std::max(b.width(), b.height()) * 0.65, 110.0, 320.0);
            if (b.adjusted(-rad, -rad, rad, rad).contains(ptr)) {
                QRadialGradient sheen(ptr, rad);
                sheen.setColorAt(0.0, QColor(255, 255, 255, hovered ? 26 : 16));
                sheen.setColorAt(0.45, alpha(kLiquidMint, hovered ? 12 : 7));
                sheen.setColorAt(1.0, QColor(0, 0, 0, 0));
                p.fillPath(shape, sheen);
            }
        }
        p.restore();
    } else {
        QLinearGradient fallback(b.topLeft(), b.bottomLeft());
        fallback.setColorAt(0.0, QColor(0x1B, 0x1D, 0x23, 240));
        fallback.setColorAt(1.0, QColor(0x13, 0x15, 0x1A, 246));
        p.fillPath(shape, fallback);
    }

    if (edge) {
        const bool glass = useLocal || useAmbient;
        // Orbiting neutral pearl-silver optical glass rim (real Apple Liquid Glass look)
        p.setBrush(Qt::NoBrush);
        const double angleDeg = g_reducedMotion ? 135.0 : std::fmod(g_liquidPhase * 24.0, 360.0);
        QConicalGradient rim(b.center(), angleDeg);
        rim.setColorAt(0.00, QColor(255, 255, 255, hovered ? 112 : (glass ? 72 : 38)));
        rim.setColorAt(0.16, alpha(kLiquidMint, hovered ? 76 : (glass ? 48 : 26)));
        rim.setColorAt(0.38, QColor(255, 255, 255, glass ? 18 : 14));
        rim.setColorAt(0.54, alpha(kLiquidCyan, hovered ? 74 : (glass ? 46 : 22)));
        rim.setColorAt(0.76, QColor(255, 255, 255, glass ? 16 : 12));
        rim.setColorAt(1.00, QColor(255, 255, 255, hovered ? 112 : (glass ? 72 : 38)));
        p.setPen(QPen(QBrush(rim), hovered ? 1.2 : 1.0));
        p.drawPath(shape);

        // Specular top-edge lens reflection
        p.save();
        p.setClipPath(shape, Qt::IntersectClip);
        QLinearGradient hl(b.topLeft(), b.topRight());
        const double focus = g_reducedMotion ? 0.5 : (0.5 + 0.16 * std::sin(g_liquidPhase * 0.55));
        hl.setColorAt(0.0, QColor(255, 255, 255, 0));
        hl.setColorAt(std::clamp(focus, 0.2, 0.8), QColor(255, 255, 255, hovered ? 138 : (glass ? 98 : 44)));
        hl.setColorAt(1.0, QColor(255, 255, 255, 0));
        p.setPen(QPen(QBrush(hl), 1.1));
        const double inset = std::min(20.0, b.width() * 0.12);
        p.drawLine(QPointF(b.left() + inset, b.top() + 0.6), QPointF(b.right() - inset, b.top() + 0.6));
        p.restore();
    }
    p.restore();
}

void paintPill(QPainter &p, const QRectF &r, double radius) {
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF b = r.adjusted(0.5, 0.5, -0.5, -0.5);
    const double rad = std::clamp(radius, 0.0, std::min(b.width(), b.height()) * 0.5);
    const QPainterPath shape = panelPath(b, rad);
    QLinearGradient bg(b.topLeft(), b.bottomLeft());
    bg.setColorAt(0.0, kPillTop);
    bg.setColorAt(1.0, kPillBottom);
    p.setPen(QPen(kPillEdge, 1.0));
    p.setBrush(bg);
    p.drawPath(shape);
    // Specular top highlight catching ambient liquid light
    QLinearGradient hi(b.topLeft(), b.topRight());
    const double focus = g_reducedMotion ? 0.5 : (0.5 + 0.14 * std::sin(g_liquidPhase * 0.55));
    hi.setColorAt(0.0, QColor(255, 255, 255, 0));
    hi.setColorAt(std::clamp(focus, 0.25, 0.75), QColor(255, 255, 255, 76));
    hi.setColorAt(1.0, QColor(255, 255, 255, 0));
    p.setClipPath(shape);
    p.setPen(QPen(QBrush(hi), 1.0));
    const double inset = std::min(rad, b.width() * 0.25);
    p.drawLine(QPointF(b.left() + inset, b.top() + 0.6), QPointF(b.right() - inset, b.top() + 0.6));
    p.restore();
}

void paintViewportFrame(QPainter &p, const QRectF &r, double radius, const QColor &surround) {
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF inner = r.adjusted(0.5, 0.5, -0.5, -0.5);
    const QPainterPath rounded = panelPath(inner, radius);
    QPainterPath outer;
    outer.addRect(r);
    const QPainterPath corners = outer.subtracted(rounded);
    p.setPen(Qt::NoPen);
    p.setBrush(surround);
    p.drawPath(corners);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(255, 255, 255, 28), 1.0));
    p.drawPath(rounded);
    p.restore();
}

QImage blurred(const QImage &src, int factor, int radius) {
    if (src.isNull()) return {};
    const QSize small(std::max(1, src.width() / factor), std::max(1, src.height() / factor));
    QImage img = src.scaled(small, Qt::IgnoreAspectRatio, Qt::SmoothTransformation).convertToFormat(QImage::Format_ARGB32_Premultiplied);
    const int w = img.width(), h = img.height();
    QImage tmp(img.size(), img.format());
    auto pass = [&](const QImage &in, QImage &out, bool horizontal) {
        for (int y = 0; y < h; ++y) {
            QRgb *o = reinterpret_cast<QRgb *>(out.scanLine(y));
            for (int x = 0; x < w; ++x) {
                int r = 0, g = 0, b = 0, a = 0, n = 0;
                for (int k = -radius; k <= radius; ++k) {
                    const int xx = horizontal ? std::clamp(x + k, 0, w - 1) : x, yy = horizontal ? y : std::clamp(y + k, 0, h - 1);
                    const QRgb c = reinterpret_cast<const QRgb *>(in.constScanLine(yy))[xx];
                    r += qRed(c), g += qGreen(c), b += qBlue(c), a += qAlpha(c), ++n;
                }
                o[x] = qRgba(r / n, g / n, b / n, a / n);
            }
        }
    };
    for (int i = 0; i < 2; ++i) {
        pass(img, tmp, true);
        pass(tmp, img, false);
    }
    return img;
}
}  // namespace theme
