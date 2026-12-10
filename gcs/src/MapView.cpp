#include "MapView.h"

#include "Imagery.h"
#include "Theme.h"

#include <QActionGroup>
#include <QConicalGradient>
#include <QKeyEvent>
#include <QMenu>
#include <QMouseEvent>
#include <QToolButton>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QHash>
#include <QFrame>
#include <QPainter>
#include <QPainterPath>
#include <QTransform>
#include <QWheelEvent>
#include <cmath>

using namespace theme;

namespace {
QRectF box(const QJsonArray &b) {
    return QRectF(QPointF(b[0].toDouble(), b[1].toDouble()), QPointF(b[2].toDouble(), b[3].toDouble()));
}
double niceStep(double metres) {  // 1, 2, 5 x 10^n
    const double p = std::pow(10.0, std::floor(std::log10(metres)));
    for (double m : {1.0, 2.0, 5.0, 10.0})
        if (m * p >= metres) return m * p;
    return 10 * p;
}

void dottedCircle(QPainter &p, const QPointF &c, double r, const QColor &col, double spacing = 6.0, double dot = 1.1) {
    if (r < 2) return;
    const int n = std::max(12, int(2 * M_PI * r / spacing));
    p.save();
    p.setPen(Qt::NoPen);
    p.setBrush(col);
    for (int i = 0; i < n; ++i) {
        const double a = 2 * M_PI * i / n;
        p.drawEllipse(QPointF(c.x() + r * std::cos(a), c.y() + r * std::sin(a)), dot, dot);
    }
    p.restore();
}

// A small caption tag above a symbol, as on the reference maps: filled for own units, outlined
// in the symbol's colour for estimates.
void drawTag(QPainter &p, const QPointF &bottomCentre, const QString &text, const QColor &fill, const QColor &ink,
             const QColor &border = QColor()) {
    p.save();
    p.setFont(ui(8, 600));
    const QFontMetricsF fm(p.font());
    const QSizeF sz(std::round(fm.horizontalAdvance(text) + 10), std::round(fm.capHeight() + 8));
    const QRectF r(std::round(bottomCentre.x() - sz.width() / 2) + 0.5, std::round(bottomCentre.y() - sz.height()) + 0.5, sz.width(), sz.height());
    p.setPen(border.isValid() ? QPen(border, 1) : Qt::NoPen);
    p.setBrush(fill);
    p.drawRect(r);
    p.setPen(ink);
    p.drawText(r, Qt::AlignCenter, text);
    p.restore();
}

// NATO APP-6 frames
QPainterPath domePath(const QPointF &c, double r) {  // friendly air: a dome open at the bottom
    QPainterPath p;
    p.moveTo(c.x() - r, c.y() + r * 0.45);
    p.arcTo(QRectF(c.x() - r, c.y() - r * 0.95, 2 * r, 2 * r), 180, -180);
    p.lineTo(c.x() + r, c.y() + r * 0.45);
    return p;
}
QPainterPath planePath(const QPointF &c, double r, double headingRad) {  // a winged drone, nose along its heading
    QPainterPath p;
    p.moveTo(r, 0);  // fuselage
    p.lineTo(-r, 0);
    p.moveTo(0.15 * r, -1.25 * r);  // wing
    p.lineTo(-0.15 * r, 0);
    p.lineTo(0.15 * r, 1.25 * r);
    p.moveTo(-0.85 * r, -0.5 * r);  // tail
    p.lineTo(-0.85 * r, 0.5 * r);
    QTransform t;
    t.translate(c.x(), c.y());
    t.rotate(-headingRad * 180.0 / M_PI);  // world heading is counter-clockwise from east; screen y points down
    return t.map(p);
}
QPainterPath diamondPath(const QPointF &c, double r) {  // hostile
    QPainterPath p;
    p.moveTo(c + QPointF(0, -r));
    p.lineTo(c + QPointF(r, 0));
    p.lineTo(c + QPointF(0, r));
    p.lineTo(c + QPointF(-r, 0));
    p.closeSubpath();
    return p;
}
QPainterPath quatrefoilPath(const QPointF &c, double r) {  // unknown
    QPainterPath p;
    const double k = r * 0.55;
    for (QPointF o : {QPointF(0, -k), QPointF(k, 0), QPointF(0, k), QPointF(-k, 0)})
        p.addEllipse(c + o, k, k);
    return p.simplified();
}
}  // namespace


// ---------------------------------------------------------------- the bottom toolbar
// The mission timeline: elapsed time, a ruler of minutes, a tick for every notable event and the
// mission's position as a mint playhead.
class MapScrubber : public QWidget {
public:
    using QWidget::QWidget;
    void set(double t, double duration, const QList<QPair<double, QColor>> &ticks) {
        t_ = t;
        duration_ = duration;
        ticks_ = ticks;
        update();
    }

protected:
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        const int n = int(t_);
        const QString now = QStringLiteral("T+%1:%2").arg(n / 60, 2, 10, QLatin1Char('0')).arg(n % 60, 2, 10, QLatin1Char('0'));
        p.setFont(ui(10, 600));
        const double lw = QFontMetricsF(p.font()).horizontalAdvance(QStringLiteral("T+000:00")) + 8;
        p.setPen(kBone);
        p.drawText(QRectF(0, 0, lw, height()), Qt::AlignLeft | Qt::AlignVCenter, now);
        const double len = duration_ > 0 ? duration_ : std::max(60.0, t_ * 1.2);
        const int m = int(len);
        const QString end = QStringLiteral("%1:%2").arg(m / 60, 2, 10, QLatin1Char('0')).arg(m % 60, 2, 10, QLatin1Char('0'));
        p.setFont(ui(9, 500));
        const double ew = QFontMetricsF(p.font()).horizontalAdvance(end) + 6;
        p.setPen(kDim);
        p.drawText(QRectF(width() - ew, 0, ew, height()), Qt::AlignRight | Qt::AlignVCenter, end);
        const double x0 = lw + 6, x1 = width() - ew - 10, base = height() / 2.0 + 5;
        if (x1 - x0 < 40) return;
        auto xAt = [&](double s) { return x0 + (x1 - x0) * std::clamp(s / len, 0.0, 1.0); };
        // the ruler: a tick every step, taller every fifth
        double step = 10;
        for (double s : {10.0, 30.0, 60.0, 120.0, 300.0, 600.0})
            if ((x1 - x0) / (len / s) >= 7) { step = s; break; } else step = s;
        p.setPen(QPen(QColor(255, 255, 255, 46), 1));
        p.drawLine(QPointF(x0, base + 0.5), QPointF(x1, base + 0.5));
        int k = 0;
        for (double s = 0; s <= len + 1e-6; s += step, ++k) {
            const double x = std::round(xAt(s)) + 0.5, h = k % 5 == 0 ? 7 : 3.5;
            p.drawLine(QPointF(x, base), QPointF(x, base - h));
        }
        // played: a mint line along the base
        p.setPen(QPen(kAcid, 2, Qt::SolidLine, Qt::FlatCap));
        p.drawLine(QPointF(x0, base + 0.5), QPointF(xAt(t_), base + 0.5));
        // events
        for (const auto &[s, c] : ticks_) {
            const double x = std::round(xAt(s)) + 0.5;
            p.setPen(QPen(c, 1.4));
            p.drawLine(QPointF(x, base - 12), QPointF(x, base - 6));
        }
        // the playhead
        const double hx = std::round(xAt(t_)) + 0.5;
        p.setPen(QPen(kAcid, 1.2));
        p.drawLine(QPointF(hx, 6), QPointF(hx, base + 5));
        QPolygonF head;
        head << QPointF(hx - 4, 4) << QPointF(hx + 4, 4) << QPointF(hx, 9);
        p.setPen(Qt::NoPen);
        p.setBrush(kAcid);
        p.drawPolygon(head);
    }

private:
    double t_ = 0, duration_ = 0;
    QList<QPair<double, QColor>> ticks_;
};

namespace {
class MapToolbar : public QWidget {
public:
    using QWidget::QWidget;

protected:
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        paintGlass(p, this, panelPath(QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5), 5));
        p.setPen(QPen(QColor(255, 255, 255, 26), 1));  // separators either side of the timeline
        for (QWidget *w : findChildren<QWidget *>(Qt::FindDirectChildrenOnly))
            if (w->property("sep").toBool()) p.drawLine(QPointF(w->x() + 0.5, 10), QPointF(w->x() + 0.5, height() - 10));
    }
};
}  // namespace

MapView::MapView(QWidget *parent) : QWidget(parent) {
    setMinimumSize(320, 240);
    setMouseTracking(true);
    setFocusPolicy(Qt::ClickFocus);
    connect(&sweepTimer_, &QTimer::timeout, this, [this]() {
        sweepAngle_ = std::fmod(sweepAngle_ + 360.0 / (8.0 * 30), 360.0);  // one turn every 8 s
        update();
    });
    sweepTimer_.start(33);
    sat_ = new SatelliteTiles(this);
    connect(sat_, &SatelliteTiles::tileReady, this, qOverload<>(&QWidget::update));
    buildControls();
}

void MapView::buildControls() {
    controls_ = new MapToolbar(this);
    auto *lay = new QHBoxLayout(controls_);
    lay->setContentsMargins(8, 6, 8, 6);
    lay->setSpacing(4);
    auto add = [&](Icon icon, const QString &tip) {
        auto *b = new QToolButton;
        b->setIcon(theme::icon(icon, 18));
        b->setIconSize(QSize(18, 18));
        b->setToolTip(tip);
        b->setObjectName(QStringLiteral("mapControl"));
        b->setFocusPolicy(Qt::NoFocus);
        b->setFixedSize(34, 34);
        lay->addWidget(b);
        return b;
    };
    auto sep = [&]() {
        auto *s = new QWidget;
        s->setFixedWidth(9);
        s->setProperty("sep", true);
        s->setAttribute(Qt::WA_TransparentForMouseEvents);
        lay->addWidget(s);
    };
    auto *layers = add(Icon::Layers, tr("Imagery and overlays"));
    rulerBtn_ = add(Icon::Ruler, tr("Measure distance and bearing: click a start, click an end (R, Esc clears)"));
    rulerBtn_->setCheckable(true);
    rulerBtn_->setShortcut(QKeySequence(Qt::Key_R));
    connect(rulerBtn_, &QToolButton::toggled, this, [this](bool on) {
        rulerOn_ = on;
        rulerPoints_ = 0;
        update();
    });
    connect(add(Icon::Fit, tr("Fit the operating area (double-click)")), &QToolButton::clicked, this, [this]() {
        userView_ = false;
        fit();
    });
    sep();
    scrubber_ = new MapScrubber;
    scrubber_->setMinimumWidth(120);
    scrubber_->setToolTip(tr("Mission time; a tick for every warning"));
    lay->addWidget(scrubber_, 1);
    sep();
    connect(add(Icon::Minus, tr("Zoom out (wheel)")), &QToolButton::clicked, this, [this]() { zoomBy(1 / 1.4); });
    connect(add(Icon::Plus, tr("Zoom in (wheel)")), &QToolButton::clicked, this, [this]() { zoomBy(1.4); });
    auto *menu = new QMenu(layers);
    auto *group = new QActionGroup(menu);
    const QString names[3] = {tr("NO IMAGERY"), tr("SIM TERRAIN"), tr("SATELLITE")};
    for (int i = 0; i < 3; ++i) {
        imageryActs_[i] = menu->addAction(names[i]);
        imageryActs_[i]->setCheckable(true);
        group->addAction(imageryActs_[i]);
        connect(imageryActs_[i], &QAction::triggered, this, [this, i]() { setImagery(Imagery(i)); });
    }
    imageryActs_[0]->setChecked(true);
    connect(menu->addAction(tr("SATELLITE LOCATION…")), &QAction::triggered, this, &MapView::satelliteLocationRequested);
    menu->addSeparator();
    auto toggle = [&](const QString &text, bool *flag) {
        QAction *a = menu->addAction(text);
        a->setCheckable(true);
        a->setChecked(*flag);
        connect(a, &QAction::toggled, this, [this, flag](bool on) {
            *flag = on;
            contourKey_.clear();
            update();
        });
    };
    toggle(tr("RADIO LINKS"), &showLinks_);
    toggle(tr("THREATS AND TRACKS"), &showEstimates_);
    toggle(tr("CONTOURS AND GRID"), &showGrid_);
    layers->setMenu(menu);
    layers->setPopupMode(QToolButton::InstantPopup);
    controls_->setFixedHeight(46);
}

void MapView::setTimeline(double t, double duration, const QList<QPair<double, QColor>> &ticks) {
    if (scrubber_) scrubber_->set(t, duration, ticks);
}

QRectF MapView::freeRect() const {
    QMargins m = insets_;
    if (width() - m.left() - m.right() < 360) m.setLeft(std::max(0, width() - m.right() - 360));
    return QRectF(rect()).adjusted(m.left(), m.top(), -m.right(), -m.bottom());
}

void MapView::placeToolbar() {
    if (!controls_) return;
    if (!userView_) fit();
    const QRectF f = freeRect();
    const double w = std::max(300.0, f.width() - 28);
    controls_->setGeometry(int(f.left() + (f.width() - w) / 2), height() - controls_->height() - 14, int(w), controls_->height());
}

void MapView::setImagery(Imagery mode) {
    imagery_ = mode;
    imageryActs_[int(mode)]->setChecked(true);
    emit imageryChanged(mode);
    update();
}

void MapView::setSimTerrain(const QImage &img, QPointF origin, double resM) {
    simTerrain_ = img;
    simTerrainWorld_ = QRectF(origin, QSizeF(img.width() * resM, img.height() * resM));
    // the contour field: the terrain, smoothed to its broad shapes
    const int f = 3;
    QImage g = img.convertToFormat(QImage::Format_Grayscale8)
                   .scaled(std::max(2, img.width() / f), std::max(2, img.height() / f), Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
    fieldW_ = g.width();
    fieldH_ = g.height();
    field_.resize(fieldW_ * fieldH_);
    for (int y = 0; y < fieldH_; ++y)
        for (int x = 0; x < fieldW_; ++x) field_[y * fieldW_ + x] = g.constScanLine(y)[x] / 255.0f;
    QVector<float> tmp(field_.size());
    const int r = 3;
    for (int pass = 0; pass < 3; ++pass) {
        for (int y = 0; y < fieldH_; ++y)
            for (int x = 0; x < fieldW_; ++x) {
                float s = 0;
                for (int k = -r; k <= r; ++k) s += field_[y * fieldW_ + std::clamp(x + k, 0, fieldW_ - 1)];
                tmp[y * fieldW_ + x] = s / (2 * r + 1);
            }
        for (int y = 0; y < fieldH_; ++y)
            for (int x = 0; x < fieldW_; ++x) {
                float s = 0;
                for (int k = -r; k <= r; ++k) s += tmp[std::clamp(y + k, 0, fieldH_ - 1) * fieldW_ + x];
                field_[y * fieldW_ + x] = s / (2 * r + 1);
            }
    }
    fieldWorld_ = simTerrainWorld_;
    buildContours();
    update();
}

void MapView::shareTerrain(const MapView &o) {
    if (o.simTerrain_.isNull()) return;
    simTerrain_ = o.simTerrain_;
    simTerrainWorld_ = o.simTerrainWorld_;
    field_ = o.field_;
    fieldW_ = o.fieldW_;
    fieldH_ = o.fieldH_;
    fieldWorld_ = o.fieldWorld_;
    buildContours();
    update();
}

void MapView::zoomBy(double factor) {
    const QPointF at(width() / 2.0, height() / 2.0);
    const QPointF w = toWorld(at);
    scale_ = std::clamp(scale_ * factor, 0.02, 20.0);
    offset_ = at - QPointF(w.x() * scale_, -w.y() * scale_);
    fitted_ = userView_ = true;
    update();
}

QPointF MapView::areaCentre() const {
    const QJsonArray a = meta_.value(QStringLiteral("area")).toArray();
    if (a.size() != 4) return {};
    return {(a[0].toDouble() + a[2].toDouble()) / 2, (a[1].toDouble() + a[3].toDouble()) / 2};
}

void MapView::drawImagery(QPainter &p) {
    if (imagery_ == Imagery::None) return;
    p.save();
    p.setRenderHint(QPainter::SmoothPixmapTransform);
    if (imagery_ == Imagery::SimTerrain && !simTerrain_.isNull()) {
        const QRectF w = simTerrainWorld_;
        p.setOpacity(0.75);
        p.drawImage(QRectF(toScreen(w.left(), w.bottom()), toScreen(w.right(), w.top())), simTerrain_);
    } else if (imagery_ == Imagery::Satellite) {
        drawSatellite(p);
    }
    p.restore();
    p.fillRect(rect(), alpha(kVoid, imagery_ == Imagery::Satellite ? 125 : 95));  // keep overlays readable
}

void MapView::drawSatellite(QPainter &p) {
    const QPointF c = areaCentre();
    auto latLonAt = [&](const QPointF &screen) {
        const QPointF w = toWorld(screen);
        return sat_->toLatLon(w.x() - c.x(), w.y() - c.y());
    };
    const QPointF nw = latLonAt(QPointF(0, 0)), se = latLonAt(QPointF(width(), height()));
    const double cosLat = std::cos(sat_->lat() * M_PI / 180.0);
    int z = std::clamp(int(std::lround(std::log2(156543.034 * cosLat * scale_))), 2, 19);
    auto tileX = [](double lon, int n) { return (lon + 180.0) / 360.0 * n; };
    auto tileY = [](double lat, int n) {
        const double r = lat * M_PI / 180.0;
        return (1.0 - std::asinh(std::tan(r)) / M_PI) / 2.0 * n;
    };
    int x0, x1, y0, y1, n;
    for (;; --z) {  // never more than ~100 tiles on screen
        n = 1 << z;
        x0 = int(std::floor(tileX(nw.y(), n))), x1 = int(std::floor(tileX(se.y(), n)));
        y0 = int(std::floor(tileY(nw.x(), n))), y1 = int(std::floor(tileY(se.x(), n)));
        if ((x1 - x0 + 1) * (y1 - y0 + 1) <= 100 || z <= 2) break;
    }
    auto screenOf = [&](int tx, int ty) {
        const double lon = double(tx) / n * 360.0 - 180.0;
        const double lat = std::atan(std::sinh(M_PI * (1.0 - 2.0 * ty / n))) * 180.0 / M_PI;
        const QPointF local = sat_->toLocal(lat, lon);
        return toScreen(local.x() + c.x(), local.y() + c.y());
    };
    for (int ty = y0; ty <= y1; ++ty)
        for (int tx = x0; tx <= x1; ++tx) {
            if (tx < 0 || ty < 0 || tx >= n || ty >= n) continue;
            const QImage img = sat_->tile(z, tx, ty);
            if (!img.isNull()) p.drawImage(QRectF(screenOf(tx, ty), screenOf(tx + 1, ty + 1)), img);
        }
}

// ---------------------------------------------------------------- contours
void MapView::buildContours() {
    contours_.clear();
    coast_ = QPainterPath();
    water_ = QImage();
    contourKey_.clear();
    if (field_.isEmpty() || fieldW_ < 3 || fieldH_ < 3) return;
    const int W = fieldW_, H = fieldH_;
    auto at = [&](int x, int y) { return field_[y * W + x]; };
    auto world = [&](double fx, double fy) {  // field sample coordinates -> world metres
        return QPointF(fieldWorld_.left() + (fx + 0.5) / W * fieldWorld_.width(),
                       fieldWorld_.bottom() - (fy + 0.5) / H * fieldWorld_.height());
    };
    // water: the featureless zones (flat on purpose) where the smoothed terrain is low
    QList<QRectF> lakes;
    for (const QJsonValue &z : static_.value(QStringLiteral("terrain")).toArray())
        if (z.toObject().value(QStringLiteral("kind")).toString() == QStringLiteral("featureless"))
            lakes << box(z.toObject().value(QStringLiteral("box")).toArray()).normalized();
    float lo = 1, hi = 0;
    for (float v : field_) lo = std::min(lo, v), hi = std::max(hi, v);
    if (hi - lo < 1e-4f) return;
    // the sea level sits just above the lakes' own value; land is everything else
    double sea = -1;
    if (!lakes.isEmpty()) {
        double sum = 0;
        int n = 0;
        for (int y = 0; y < H; ++y)
            for (int x = 0; x < W; ++x)
                for (const QRectF &l : lakes)
                    if (l.adjusted(l.width() * 0.3, l.height() * 0.3, -l.width() * 0.3, -l.height() * 0.3).contains(world(x, y))) sum += at(x, y), ++n;
        if (n) sea = sum / n + 0.025;
    }
    auto wet = [&](int x, int y) {
        if (sea < 0 || at(x, y) > sea) return false;
        const QPointF w = world(x, y);
        for (const QRectF &l : lakes)
            if (l.adjusted(-l.width() * 0.3, -l.height() * 0.3, l.width() * 0.3, l.height() * 0.3).contains(w)) return true;
        return false;
    };
    if (sea > 0) {
        water_ = QImage(W, H, QImage::Format_ARGB32_Premultiplied);
        for (int y = 0; y < H; ++y) {
            QRgb *row = reinterpret_cast<QRgb *>(water_.scanLine(H - 1 - y));  // stored south-up, as world y runs
            for (int x = 0; x < W; ++x) row[x] = wet(x, y) ? qRgba(5, 7, 8, 255) : qRgba(0, 0, 0, 0);
        }
    }
    // marching squares, with the segments joined into polylines and drawn as smooth curves
    auto trace = [&](double level, auto inside) {
        struct Seg { QPointF a, b; qint64 ea, eb; };
        QVector<Seg> segs;
        QHash<qint64, QVector<int>> byEdge;
        auto lerp = [&](int x0, int y0, int x1, int y1) {
            const double v0 = at(x0, y0), v1 = at(x1, y1);
            const double t = std::abs(v1 - v0) < 1e-9 ? 0.5 : std::clamp((level - v0) / (v1 - v0), 0.0, 1.0);
            return world(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t);
        };
        for (int y = 0; y + 1 < H; ++y)
            for (int x = 0; x + 1 < W; ++x) {
                if (!inside(x, y)) continue;
                const double v[4] = {at(x, y), at(x + 1, y), at(x + 1, y + 1), at(x, y + 1)};
                const int code = (v[0] > level) | (v[1] > level) << 1 | (v[2] > level) << 2 | (v[3] > level) << 3;
                if (code == 0 || code == 15) continue;
                const qint64 eid[4] = {qint64(y * W + x) * 2, qint64(y * W + x + 1) * 2 + 1, qint64((y + 1) * W + x) * 2, qint64(y * W + x) * 2 + 1};
                auto pt = [&](int e) {
                    switch (e) {
                    case 0: return lerp(x, y, x + 1, y);
                    case 1: return lerp(x + 1, y, x + 1, y + 1);
                    case 2: return lerp(x, y + 1, x + 1, y + 1);
                    default: return lerp(x, y, x, y + 1);
                    }
                };
                auto add = [&](int e0, int e1) {
                    byEdge[eid[e0]].append(int(segs.size()));
                    byEdge[eid[e1]].append(int(segs.size()));
                    segs.append({pt(e0), pt(e1), eid[e0], eid[e1]});
                };
                const bool centreHigh = (v[0] + v[1] + v[2] + v[3]) / 4 > level;
                switch (code) {
                case 1: case 14: add(3, 0); break;
                case 2: case 13: add(0, 1); break;
                case 3: case 12: add(3, 1); break;
                case 4: case 11: add(1, 2); break;
                case 6: case 9: add(0, 2); break;
                case 7: case 8: add(3, 2); break;
                case 5:
                    if (centreHigh) add(3, 2), add(0, 1);
                    else add(3, 0), add(1, 2);
                    break;
                case 10:
                    if (centreHigh) add(3, 0), add(1, 2);
                    else add(0, 1), add(3, 2);
                    break;
                }
            }
        QPainterPath path;
        QVector<bool> used(segs.size(), false);
        for (int s = 0; s < segs.size(); ++s) {
            if (used[s]) continue;
            used[s] = true;
            QList<QPointF> line{segs[s].a, segs[s].b};
            auto grow = [&](qint64 edge, bool front) {
                for (;;) {
                    int next = -1;
                    for (int c : byEdge.value(edge))
                        if (!used[c]) { next = c; break; }
                    if (next < 0) return;
                    used[next] = true;
                    const Seg &g = segs[next];
                    const bool fromA = g.ea == edge;
                    const QPointF p2 = fromA ? g.b : g.a;
                    if (front) line.prepend(p2);
                    else line.append(p2);
                    edge = fromA ? g.eb : g.ea;
                }
            };
            grow(segs[s].eb, false);
            grow(segs[s].ea, true);
            if (line.size() < 4) continue;  // specks
            path.moveTo(line[0]);
            for (int i = 1; i + 1 < line.size(); ++i) path.quadTo(line[i], (line[i] + line[i + 1]) / 2);
            path.lineTo(line.last());
        }
        return path;
    };
    const int levels = 18;
    for (int i = 1; i < levels; ++i) {
        const double level = lo + (hi - lo) * i / levels;
        if (sea > 0 && level <= sea) continue;
        contours_.append({trace(level, [&](int x, int y) {
                              return !(wet(x, y) && wet(x + 1, y) && wet(x, y + 1) && wet(x + 1, y + 1));
                          }),
                          i % 4 == 0});
    }
    if (sea > 0)
        coast_ = trace(sea, [&](int x, int y) {
            const QPointF w = world(x + 0.5, y + 0.5);
            for (const QRectF &l : lakes)
                if (l.adjusted(-l.width() * 0.3, -l.height() * 0.3, l.width() * 0.3, l.height() * 0.3).contains(w)) return true;
            return false;
        });
}

void MapView::drawContours(QPainter &p) {
    const qreal dpr = frameImg_.isNull() ? devicePixelRatioF() : frameImg_.devicePixelRatio();
    const QString key = QStringLiteral("%1 %2 %3 %4x%5 %6").arg(scale_, 0, 'g', 10).arg(offset_.x(), 0, 'f', 2).arg(offset_.y(), 0, 'f', 2)
                            .arg(width()).arg(height()).arg(dpr);
    if (key != contourKey_) {  // re-rendered only when the view moves
        contourKey_ = key;
        contourImg_ = QImage(size() * dpr, QImage::Format_ARGB32_Premultiplied);
        contourImg_.setDevicePixelRatio(dpr);
        contourImg_.fill(Qt::transparent);
        QPainter c(&contourImg_);
        c.setRenderHint(QPainter::Antialiasing);
        c.setRenderHint(QPainter::SmoothPixmapTransform);
        QTransform t;
        t.translate(offset_.x(), offset_.y());
        t.scale(scale_, -scale_);
        c.setTransform(t);
        if (!water_.isNull())  // water: darker than the land, with a soft edge
            c.drawImage(QRectF(fieldWorld_.left(), fieldWorld_.top(), fieldWorld_.width(), fieldWorld_.height()), water_);
        auto stroke = [&](const QPainterPath &path, const QColor &col, double w) {
            QPen pen(col, w);
            pen.setCosmetic(true);
            pen.setCapStyle(Qt::RoundCap);
            pen.setJoinStyle(Qt::RoundJoin);
            c.setPen(pen);
            c.setBrush(Qt::NoBrush);
            c.drawPath(path);
        };
        for (const Contour &k : contours_) stroke(k.path, QColor(255, 255, 255, k.major ? 62 : 26), k.major ? 1.0 : 0.8);
        if (!coast_.isEmpty()) {  // the coastline glows
            stroke(coast_, QColor(255, 255, 255, 12), 9);
            stroke(coast_, QColor(255, 255, 255, 26), 5);
            stroke(coast_, QColor(255, 255, 255, 60), 2.6);
            stroke(coast_, QColor(255, 255, 255, 235), 1.1);
        }
        // fade out toward the edge of the terrain instead of stopping at a hard line
        c.resetTransform();
        const QRectF R = QRectF(toScreen(fieldWorld_.left(), fieldWorld_.bottom()), toScreen(fieldWorld_.right(), fieldWorld_.top())).normalized();
        c.setCompositionMode(QPainter::CompositionMode_DestinationIn);
        const double fx = std::min(R.width() * 0.12, 140.0), fy = std::min(R.height() * 0.12, 140.0);
        QLinearGradient h(R.left(), 0, R.right(), 0), v(0, R.top(), 0, R.bottom());
        h.setColorAt(0, Qt::transparent);
        h.setColorAt(fx / R.width(), Qt::black);
        h.setColorAt(1 - fx / R.width(), Qt::black);
        h.setColorAt(1, Qt::transparent);
        v.setColorAt(0, Qt::transparent);
        v.setColorAt(fy / R.height(), Qt::black);
        v.setColorAt(1 - fy / R.height(), Qt::black);
        v.setColorAt(1, Qt::transparent);
        c.fillRect(QRectF(0, 0, width(), height()), h);
        c.fillRect(QRectF(0, 0, width(), height()), v);
    }
    p.drawImage(QPointF(0, 0), contourImg_);
}

void MapView::setSweep(bool on) {
    sweepOn_ = on;
    if (on) sweepTimer_.start(33);
    else sweepTimer_.stop();
    update();
}

void MapView::setStatic(const QJsonObject &meta, const QJsonObject &stat) {
    meta_ = meta;
    static_ = stat;
    fitted_ = false;
    buildContours();
    fit();
}

void MapView::setFrame(const QJsonObject &frame) {
    frame_ = frame;
    if (!sweepOn_) update();
}

QPointF MapView::toScreen(double x, double y) const { return {offset_.x() + x * scale_, offset_.y() - y * scale_}; }

QPointF MapView::toWorld(const QPointF &s) const {
    return {(s.x() - offset_.x()) / scale_, (offset_.y() - s.y()) / scale_};
}

void MapView::fit() {
    const QJsonArray a = meta_.value(QStringLiteral("area")).toArray();
    if (a.size() != 4 || width() < 10) return;
    const double w = a[2].toDouble() - a[0].toDouble(), h = a[3].toDouble() - a[1].toDouble();
    const QRectF f = freeRect();
    scale_ = 0.9 * std::min(f.width() / w, f.height() / h);
    offset_ = QPointF(f.left() + (f.width() - w * scale_) / 2 - a[0].toDouble() * scale_,
                      f.top() + (f.height() + h * scale_) / 2 + a[1].toDouble() * scale_);
    fitted_ = true;
    update();
}

void MapView::resizeEvent(QResizeEvent *) {
    if (!fitted_ || !userView_) fit();  // keep the area fitted until the operator pans or zooms
    placeToolbar();
}

QPointF MapView::dronePos(const QJsonObject &d) const {
    if (truth_) return {d.value(QStringLiteral("tx")).toDouble(), d.value(QStringLiteral("ty")).toDouble()};
    if (d.value(QStringLiteral("gx")).isNull()) return {qQNaN(), qQNaN()};
    return {d.value(QStringLiteral("gx")).toDouble(), d.value(QStringLiteral("gy")).toDouble()};
}

void MapView::drawGraticule(QPainter &p) {
    // a sparse field of dots: enough to read distance, nothing to read
    const QPointF tl = toWorld(QPointF(0, 0)), br = toWorld(QPointF(width(), height()));
    const double step = niceStep(48.0 / scale_);
    p.setPen(Qt::NoPen);
    p.setBrush(kGridDot);
    for (double x = std::floor(tl.x() / step) * step; x <= br.x(); x += step)
        for (double y = std::floor(br.y() / step) * step; y <= tl.y(); y += step)
            p.drawRect(QRectF(toScreen(x, y) - QPointF(0.7, 0.7), QSizeF(1.4, 1.4)));
}

void MapView::paintEvent(QPaintEvent *) {
    // the scene is drawn into an image first, so the glass panels can show a blurred copy of it
    const qreal dpr = devicePixelRatioF();
    const QSize px = size() * dpr;
    if (frameImg_.size() != px) {
        frameImg_ = QImage(px, QImage::Format_ARGB32_Premultiplied);
        frameImg_.setDevicePixelRatio(dpr);
    }
    {
        QPainter p(&frameImg_);
        paintScene(p);
    }
    QPainter(this).drawImage(QPointF(0, 0), frameImg_);
}

void MapView::glassRect(QPainter &p, const QRectF &r, double cut) {
    const QPainterPath shape = panelPath(r, 4, cut);
    p.save();
    if (!glass_.isNull()) {
        p.setClipPath(shape);
        p.setRenderHint(QPainter::SmoothPixmapTransform);
        p.drawImage(QRectF(0, 0, width(), height()), glass_);
        p.setClipping(false);
    }
    QLinearGradient g(r.topLeft(), r.bottomLeft());
    g.setColorAt(0, QColor(0x2A, 0x2F, 0x33, glass_.isNull() ? 235 : 120));
    g.setColorAt(1, QColor(0x15, 0x18, 0x1A, glass_.isNull() ? 240 : 160));
    p.fillPath(shape, g);
    p.setPen(QPen(QColor(255, 255, 255, 34), 1));
    p.setBrush(Qt::NoBrush);
    p.drawPath(shape);
    p.restore();
}

void MapView::paintScene(QPainter &p) {
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), kDeep);
    const QJsonArray area = meta_.value(QStringLiteral("area")).toArray();
    if (area.size() != 4) {
        p.setPen(kDim);
        p.setFont(ui(11));
        p.drawText(rect(), Qt::AlignCenter, tr("NO PICTURE YET\n\nStart a scenario in the Simulator area, then log in."));
        return;
    }
    drawImagery(p);
    if (showGrid_) {
        if (!contours_.isEmpty() && imagery_ != Imagery::Satellite) drawContours(p);
        else drawGraticule(p);
    }
    auto rectOf = [this](const QRectF &w) {
        return QRectF(toScreen(w.left(), w.bottom()), toScreen(w.right(), w.top())).normalized();
    };
    // operating area
    {
        const QRectF ar = rectOf(QRectF(QPointF(area[0].toDouble(), area[1].toDouble()), QPointF(area[2].toDouble(), area[3].toDouble())));
        p.setPen(QPen(alpha(kBone, 30), 1, Qt::DashLine));
        p.setBrush(Qt::NoBrush);
        p.drawRect(ar.adjusted(0.5, 0.5, -0.5, -0.5));
        drawBrackets(p, ar.adjusted(0.5, 0.5, -0.5, -0.5), alpha(kBone, 200), 16, 1);
    }

    // terrain where map-matching cannot help: amber, dot-filled, with a card (drawn last)
    QList<QPair<QRectF, QString>> zoneCards;
    for (const QJsonValue &z : static_.value(QStringLiteral("terrain")).toArray()) {
        const QJsonObject o = z.toObject();
        const QRectF r = rectOf(box(o.value(QStringLiteral("box")).toArray()));
        // map-matching blind: an amber sector with a dot fill, as caution zones are drawn
        p.fillRect(r, alpha(kWarn, 22));
        p.setPen(Qt::NoPen);
        p.setBrush(alpha(kWarn, 150));
        const double step = 7;
        for (double x = r.left() + step / 2; x < r.right(); x += step)
            for (double y = r.top() + step / 2; y < r.bottom(); y += step) p.drawRect(QRectF(x - 0.6, y - 0.6, 1.2, 1.2));
        p.setPen(QPen(alpha(kWarn, 230), 1));
        p.setBrush(Qt::NoBrush);
        p.drawRect(r.adjusted(0.5, 0.5, -0.5, -0.5));
        zoneCards.append({r, o.value(QStringLiteral("kind")).toString()});
    }
    // ground station: range rings, radio range, sweep, installation symbol
    const QJsonArray ground = meta_.value(QStringLiteral("ground")).toArray();
    QPointF gs;
    if (ground.size() == 2) {
        gs = toScreen(ground[0].toDouble(), ground[1].toDouble());
        const double radio = meta_.value(QStringLiteral("radio_range")).toDouble(0);
        p.setBrush(Qt::NoBrush);
        if (radio > 0) dottedCircle(p, gs, radio * scale_, alpha(kAcid, 90), 8.0, 1.0);
        if (sweepOn_ && radio > 0) {
            QConicalGradient g(gs, -sweepAngle_);
            g.setColorAt(0.0, alpha(kAcid, 70));
            g.setColorAt(0.06, alpha(kAcid, 0));
            g.setColorAt(1.0, alpha(kAcid, 0));
            p.setPen(Qt::NoPen);
            p.setBrush(g);
            p.drawEllipse(gs, radio * scale_, radio * scale_);
        }
        // the ground station: a mint target, rings and ticks
        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(alpha(kAcid, 60), 1));
        p.drawEllipse(gs, 30, 30);
        p.setPen(QPen(kAcid, 1.4));
        p.drawEllipse(gs, 17, 17);
        for (int i = 0; i < 4; ++i) {
            const double a = M_PI / 2 * i;
            const QPointF u(std::cos(a), std::sin(a));
            p.drawLine(gs + u * 21, gs + u * 27);
        }
        p.setPen(Qt::NoPen);
        p.setBrush(alpha(kAcid, 50));
        p.drawEllipse(gs, 10, 10);
        p.setBrush(kAcid);
        p.drawEllipse(gs, 4, 4);
        drawTag(p, gs + QPointF(0, 50), tr("GROUND STATION"), kAcid, kVoid);
    }

    // simulation truth: threats and intruders
    if (truth_) {
        auto threat = [&](const QJsonValue &v, const QString &name) {
            const QJsonObject o = v.toObject();
            const QPointF c = toScreen(o.value(QStringLiteral("x")).toDouble(), o.value(QStringLiteral("y")).toDouble());
            const double r = o.value(QStringLiteral("radius")).toDouble() * scale_;
            p.setPen(Qt::NoPen);
            p.setBrush(alpha(kHostile, 16));
            p.drawEllipse(c, r, r);
            dottedCircle(p, c, r, alpha(kHostile, 170), 6.0, 1.1);
            p.setPen(QPen(kHostile, 1.6));
            p.setBrush(alpha(kHostile, 60));
            p.drawPath(diamondPath(c, 8));
            drawTag(p, c + QPointF(0, -12), name, alpha(kVoid, 220), kHostile, alpha(kHostile, 180));
        };
        for (const QJsonValue &j : static_.value(QStringLiteral("jammers")).toArray()) threat(j, tr("JAMMER"));
        for (const QJsonValue &s : static_.value(QStringLiteral("spoofers")).toArray()) threat(s, tr("SPOOFER"));
        for (const QJsonValue &ev : static_.value(QStringLiteral("emitters")).toArray()) {
            const QJsonObject e = ev.toObject();
            const QPointF c = toScreen(e.value(QStringLiteral("x")).toDouble(), e.value(QStringLiteral("y")).toDouble());
            p.setPen(QPen(kUnknown, 1.2));
            p.setBrush(alpha(kUnknown, 40));
            p.drawPath(quatrefoilPath(c, 7));
        }
        for (const QJsonValue &iv : frame_.value(QStringLiteral("i")).toArray()) {
            const QJsonArray a = iv.toArray();
            const QPointF c = toScreen(a[0].toDouble(), a[1].toDouble());
            p.setPen(QPen(kHostile, 1.6));
            p.setBrush(alpha(kHostile, 90));
            p.drawPath(diamondPath(c, 7));
        }
    }

    // radio links
    QHash<int, QPointF> where;
    const QJsonArray drones = frame_.value(QStringLiteral("d")).toArray();
    QHash<int, QString> airframe;  // multirotor | wing | quadplane, from the scenario's static data
    for (const QJsonValue &v : static_.value(QStringLiteral("drones")).toArray())
        airframe.insert(v.toObject().value(QStringLiteral("id")).toInt(), v.toObject().value(QStringLiteral("airframe")).toString());
    for (const QJsonValue &dv : drones) where.insert(dv.toObject().value(QStringLiteral("id")).toInt(), dronePos(dv.toObject()));
    if (ground.size() == 2) where.insert(0, QPointF(ground[0].toDouble(), ground[1].toDouble()));
    p.setPen(QPen(alpha(kCyan, 55), 1, Qt::DashLine));
    for (const QJsonValue &ev : showLinks_ ? frame_.value(QStringLiteral("e")).toArray() : QJsonArray()) {
        const QJsonArray e = ev.toArray();
        const QPointF a = where.value(e[0].toInt(), {qQNaN(), qQNaN()}), b = where.value(e[1].toInt(), {qQNaN(), qQNaN()});
        if (!std::isnan(a.x()) && !std::isnan(b.x())) p.drawLine(toScreen(a.x(), a.y()), toScreen(b.x(), b.y()));
    }

    // fused estimates from the ground station
    for (const QJsonValue &ev : showEstimates_ ? frame_.value(QStringLiteral("est")).toArray() : QJsonArray()) {
        const QJsonObject e = ev.toObject();
        const QString kind = e.value(QStringLiteral("kind")).toString();
        const QPointF c = toScreen(e.value(QStringLiteral("x")).toDouble(), e.value(QStringLiteral("y")).toDouble());
        const double s = e.value(QStringLiteral("s")).toDouble() * scale_;
        const bool hostile = kind != QStringLiteral("rf.emitter");
        const QColor col = hostile ? kHostile : kUnknown;
        if (kind != QStringLiteral("uav.track")) {
            if (s <= 150) {
                p.setPen(Qt::NoPen);
                p.setBrush(alpha(col, 20));
                p.drawEllipse(c, s, s);
            }
            dottedCircle(p, c, s, alpha(col, 190), 5.0, 1.0);
        }
        p.setPen(QPen(col, 1.6));
        p.setBrush(alpha(col, 70));
        p.drawPath(hostile ? diamondPath(c, 7) : quatrefoilPath(c, 7));
        const QString tag = kind == QStringLiteral("gnss.jammer")       ? tr("JAMMER")
                            : kind == QStringLiteral("gnss.spoof_zone") ? tr("SPOOF ZONE")
                            : kind == QStringLiteral("uav.track")       ? tr("TRK T%1").arg(e.value(QStringLiteral("id")).toInt())
                                                                        : tr("EMIT E%1").arg(e.value(QStringLiteral("id")).toInt());
        drawTag(p, c + QPointF(0, -11), tag, alpha(kVoid, 220), col, alpha(col, 170));
    }

    // drones
    QList<QPair<QPointF, QJsonObject>> chosen;
    for (const QJsonValue &dv : drones) {
        const QJsonObject d = dv.toObject();
        const int id = d.value(QStringLiteral("id")).toInt();
        const QPointF w = dronePos(d);
        if (std::isnan(w.x())) continue;
        const QPointF c = toScreen(w.x(), w.y());
        const bool alive = d.value(QStringLiteral("alive")).toInt() == 1;
        const int lvl = std::clamp(d.value(QStringLiteral("lvl")).toInt(), 0, 2);
        const QColor edge = !alive ? kDim : lvl == 2 ? kHostile : lvl == 1 ? kUnknown : kFriendly;
        if (truth_ && alive) {  // the drone's own belief, tied to the truth
            const QPointF est = toScreen(d.value(QStringLiteral("ex")).toDouble(), d.value(QStringLiteral("ey")).toDouble());
            p.setPen(QPen(alpha(edge, 150), 1, Qt::DotLine));
            p.drawLine(c, est);
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(est, 3, 3);
        }
        if (alive && !d.value(QStringLiteral("sx")).isNull()) {  // heading: toward its setpoint
            const QPointF sp = toScreen(d.value(QStringLiteral("sx")).toDouble(), d.value(QStringLiteral("sy")).toDouble());
            const QLineF l(c, sp);
            if (l.length() > 12) {
                QLineF stem(c, sp);
                stem.setLength(22);
                p.setPen(QPen(alpha(edge, 200), 1.4));
                p.drawLine(stem);
            }
        }
        const QString kind = airframe.value(id);
        const bool onWing = kind == QStringLiteral("wing") || (kind == QStringLiteral("quadplane") && d.value(QStringLiteral("air")).toString() != QStringLiteral("hover"));
        // a framed tile holding the airframe symbol
        const QRectF tile(c - QPointF(13.5, 13.5), QSizeF(27, 27));
        p.setPen(QPen(QColor(255, 255, 255, alive ? 40 : 22), 1));
        p.setBrush(QColor(0x0B, 0x0D, 0x0E, 235));
        p.drawRect(tile);
        drawBrackets(p, tile, alpha(edge, alive ? 255 : 110), 5, 1.2);
        if (onWing && d.contains(QStringLiteral("hdg"))) {
            p.setPen(QPen(edge, 1.8, Qt::SolidLine, Qt::RoundCap));
            p.setBrush(Qt::NoBrush);
            p.drawPath(planePath(c, 8, d.value(QStringLiteral("hdg")).toDouble()));
        } else {
            p.setPen(QPen(edge, 1.6));
            p.setBrush(alpha(alive ? edge : kDim, alive ? 60 : 20));
            p.drawPath(domePath(c + QPointF(0, 2), 7));
        }
        if (!alive) {
            p.setPen(QPen(kHostile, 1.6));
            p.drawLine(c + QPointF(-6, -6), c + QPointF(6, 6));
            p.drawLine(c + QPointF(-6, 6), c + QPointF(6, -6));
        }
        QString label = QStringLiteral("D%1").arg(id);
        if (d.value(QStringLiteral("lead")).toInt() && d.value(QStringLiteral("quorum")).toInt()) label += QStringLiteral(" LEAD");
        const bool picked = selected_.contains(id);
        drawTag(p, c + QPointF(0, -19), label, picked ? kAcid : alive ? kBone : kPanelRaised, alive || picked ? kVoid : kDim);
        if (d.value(QStringLiteral("liar")).toBool())
            drawTag(p, c + QPointF(0, 32), tr("QUARANTINED"), kSignal, kVoid);
        if (selected_.contains(id)) chosen.append({c, d});
    }
    // the scene so far is what the glass shows; cards drawn after this frost over it
    if (glass_.isNull() || !glassClock_.isValid() || glassClock_.elapsed() > 90) {
        glass_ = blurred(frameImg_, int(std::lround(5 * frameImg_.devicePixelRatio())), 2);
        if (glassSource_) theme::setGlassSource(this, glass_);
        glassClock_.restart();
    }
    for (const auto &[r, kind] : zoneCards) {  // caution zones: a leader line to a small card
        p.setFont(ui(9));
        const double cardW = std::max(150.0, QFontMetricsF(p.font()).horizontalAdvance(tr("Map-matching blind · 00.00 km²")) + 24);
        const bool flip = r.right() + 40 + cardW > freeRect().right() - 8;  // keep clear of the right panels
        const QPointF from = flip ? r.topLeft() + QPointF(1, 1) : r.topRight() + QPointF(-1, 1);
        const QPointF knee = from + QPointF(flip ? -22 : 22, -22);
        const QPointF to = knee + QPointF(flip ? -18 : 18, 0);
        p.setPen(QPen(alpha(kWarn, 220), 1));
        p.drawLine(from, knee);
        p.drawLine(knee, to);
        p.setPen(Qt::NoPen);
        p.setBrush(kWarn);
        p.drawEllipse(from, 2.2, 2.2);
        const double km2 = r.width() * r.height() / (scale_ * scale_) / 1e6;
        const QString title = kind == QStringLiteral("featureless") ? tr("FEATURELESS") : tr("REPETITIVE");
        const QString line = tr("Map-matching blind · %1 km²").arg(km2, 0, 'f', km2 < 10 ? 2 : 1);
        p.setFont(ui(9));
        const double w = std::max(cardW, QFontMetricsF(p.font()).horizontalAdvance(line) + 24);
        const QRectF card(flip ? to.x() - w : to.x(), to.y() - 21, w, 44);
        glassRect(p, card);
        p.setPen(Qt::NoPen);
        p.setBrush(kWarn);
        p.drawRect(QRectF(card.left(), card.top() + 8, 2, card.height() - 16));
        p.setFont(ui(9, 600));
        p.setPen(kWarn);
        p.drawText(QPointF(card.left() + 12, card.top() + 18), title);
        p.setFont(ui(9));
        p.setPen(kBone);
        p.drawText(QPointF(card.left() + 12, card.top() + 34), line);
    }
    for (const auto &[at, d] : chosen) {  // targeting brackets on every selected drone
        p.setPen(QPen(alpha(kAcid, 90), 1));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(at, 26, 26);
        drawBrackets(p, QRectF(at - QPointF(19.5, 19.5), QSizeF(39, 39)), kAcid, 7, 1.4);
    }
    if (chosen.size() == 1) drawCallout(p, chosen.first().first, chosen.first().second);
    if (boxing_) {
        p.setPen(QPen(kAcid, 1, Qt::DashLine));
        p.setBrush(alpha(kAcid, 18));
        p.drawRect(QRectF(boxFrom_, cursor_).normalized());
    }
    if (hasPicked_) {
        const QPointF c = toScreen(picked_.x(), picked_.y());
        p.setPen(QPen(kAcid, 1.4));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(c, 9, 9);
        p.drawLine(c - QPointF(14, 0), c - QPointF(5, 0));
        p.drawLine(c + QPointF(5, 0), c + QPointF(14, 0));
        p.drawLine(c - QPointF(0, 14), c - QPointF(0, 5));
        p.drawLine(c + QPointF(0, 5), c + QPointF(0, 14));
        p.setFont(ui(9));
        p.drawText(c + QPointF(12, 18), QStringLiteral("%1 E  %2 N").arg(qRound(picked_.x())).arg(qRound(picked_.y())));
    }
    drawRuler(p);
    drawInstruments(p);
}

void MapView::drawCallout(QPainter &p, const QPointF &at, const QJsonObject &d) {
    static const char *kNav[] = {"Nominal", "Degraded", "Lost"};
    const int lvl = std::clamp(d.value(QStringLiteral("lvl")).toInt(), 0, 2);
    const QList<QPair<QString, QString>> rows{
        {tr("Navigation"), QString::fromLatin1(kNav[lvl])},
        {tr("Battery"), QStringLiteral("%1%").arg(qRound(d.value(QStringLiteral("bat")).toDouble() * 100))},
        {tr("Position σ"), QStringLiteral("±%1 m").arg(d.value(QStringLiteral("sig")).toDouble(), 0, 'f', 1)},
    };
    const QString title = QStringLiteral("D%1").arg(d.value(QStringLiteral("id")).toInt());
    const QFont tf = ui(12, 600), rf = ui(9);
    const QFontMetricsF tm(tf), rm(rf);
    const double w = 176, rowH = rm.height() + 5;
    const QSizeF size(w, 14 + tm.height() + 8 + rows.size() * rowH + 8);
    const bool left = at.x() + 30 + size.width() > freeRect().right() - 8;  // flip to stay clear of the panels
    QRectF box(left ? at + QPointF(-30 - size.width(), -30) : at + QPointF(30, -30), size);
    box.moveTop(std::clamp(box.top(), 8.0, height() - size.height() - 8.0));
    p.setPen(QPen(kAcid, 1));
    const QPointF anchor = (left ? box.topRight() : box.topLeft()) + QPointF(0, 18);
    const QPointF start = at + QPointF(left ? -19.5 : 19.5, 0);
    p.drawPolyline(QPolygonF{start, QPointF((start.x() + anchor.x()) / 2, start.y()), QPointF((start.x() + anchor.x()) / 2, anchor.y()), anchor});
    glassRect(p, box, 10);
    p.setPen(Qt::NoPen);
    p.setBrush(kAcid);
    p.drawRect(QRectF(box.left(), box.top() + 10, 2, 22));
    p.setFont(tf);
    p.setPen(kBone);
    p.drawText(QPointF(box.left() + 12, box.top() + 10 + tm.ascent()), title);
    const QColor navCol = lvl == 2 ? kHostile : lvl == 1 ? kUnknown : kAcid;
    drawTag(p, QPointF(box.right() - 12 - rm.horizontalAdvance(rows[0].second) / 2 - 5, box.top() + 10 + tm.height() - 1),
            rows[0].second.toUpper(), alpha(navCol, 40), navCol, alpha(navCol, 150));
    p.setFont(rf);
    double y = box.top() + 14 + tm.height() + 8;
    for (const auto &[k, v] : rows) {
        p.setPen(kDim);
        p.drawText(QRectF(box.left() + 12, y, w - 24, rowH), Qt::AlignLeft | Qt::AlignVCenter, k);
        p.setPen(kBone);
        p.drawText(QRectF(box.left() + 12, y, w - 24, rowH), Qt::AlignRight | Qt::AlignVCenter, v);
        y += rowH;
    }
}

void MapView::drawRuler(QPainter &p) {
    if (!rulerOn_ || rulerPoints_ == 0) return;
    const QPointF b = rulerPoints_ == 2 ? rulerB_ : toWorld(cursor_);
    const QPointF sa = toScreen(rulerA_.x(), rulerA_.y()), sb = toScreen(b.x(), b.y());
    const double dx = b.x() - rulerA_.x(), dy = b.y() - rulerA_.y();
    const double dist = std::hypot(dx, dy);
    const double bearing = std::fmod(std::atan2(dx, dy) * 180.0 / M_PI + 360.0, 360.0);  // from north, clockwise
    p.setPen(QPen(kCyan, 1.4, Qt::DashLine));
    p.drawLine(sa, sb);
    p.setPen(Qt::NoPen);
    p.setBrush(kCyan);
    p.drawEllipse(sa, 3, 3);
    p.drawEllipse(sb, 3, 3);
    const QString text = QStringLiteral("%1   %2°").arg(dist >= 1000 ? QStringLiteral("%1 KM").arg(dist / 1000, 0, 'f', 2)
                                                                     : QStringLiteral("%1 M").arg(qRound(dist)))
                             .arg(qRound(bearing) % 360, 3, 10, QLatin1Char('0'));
    p.setFont(ui(10, 500));
    const QFontMetrics fm(p.font());
    const QRectF box(sb + QPointF(12, -28), QSizeF(fm.horizontalAdvance(text) + 14, fm.height() + 8));
    p.setPen(QPen(alpha(kCyan, 160), 1));
    p.setBrush(alpha(kPanel, 235));
    p.drawRoundedRect(box, 3, 3);
    p.setPen(kCyan);
    p.drawText(box, Qt::AlignCenter, text);
}

void MapView::drawInstruments(QPainter &p) {
    if (imagery_ == Imagery::Satellite) {
        p.setFont(ui(9.5));
        p.setPen(alpha(kBone, 150));
        p.drawText(QPointF(14, height() - 32), SatelliteTiles::attribution());
    }
    // the chip strip across the top: what is on the map, at a glance
    {
        const QJsonArray drones = frame_.value(QStringLiteral("d")).toArray();
        int alive = 0;
        for (const QJsonValue &v : drones) alive += v.toObject().value(QStringLiteral("alive")).toInt() == 1;
        int tracks = 0, threats = 0;
        for (const QJsonValue &v : frame_.value(QStringLiteral("est")).toArray()) {
            const QString k = v.toObject().value(QStringLiteral("kind")).toString();
            if (k == QStringLiteral("uav.track")) ++tracks;
            else ++threats;
        }
        const QRectF free = freeRect();
        // what the map shows and where the cursor is, centred over the free part of the map
        QList<std::tuple<QString, QString, QColor>> chips;
        if (!glassSource_) {  // the operations map has its mission card; the console's map counts here
            chips << std::tuple<QString, QString, QColor>{tr("Drones"), QStringLiteral("%1 / %2").arg(alive).arg(drones.size()), alive == drones.size() ? kBone : kUnknown}
                  << std::tuple<QString, QString, QColor>{tr("Threats"), QString::number(threats), threats ? kHostile : kBone}
                  << std::tuple<QString, QString, QColor>{tr("Tracks"), QString::number(tracks), tracks ? kHostile : kBone};
        }
        chips << std::tuple<QString, QString, QColor>{tr("View"), truth_ ? tr("SIMULATION TRUTH") : tr("GROUND PICTURE"), truth_ ? kSignal : kBone};
        const QPointF cw = toWorld(hasCursor_ ? cursor_ : free.center());
        chips << std::tuple<QString, QString, QColor>{tr("Coordinates"), QStringLiteral("%1 E  %2 N").arg(qRound(cw.x()), 5).arg(qRound(cw.y()), 5), hasCursor_ ? kCyan : kDim};
        chips << std::tuple<QString, QString, QColor>{tr("Scale"), QStringLiteral("1 px = %1 m").arg(1.0 / scale_, 0, 'f', 1), kBone};
        // measure, then draw centred (dropping chips from the end if they do not fit)
        auto widthOf = [](const std::tuple<QString, QString, QColor> &c) {
            return QFontMetricsF(ui(8.5, 500)).horizontalAdvance(std::get<0>(c).toUpper()) +
                   QFontMetricsF(ui(9.5, 500)).horizontalAdvance(std::get<1>(c)) + 35;
        };
        double total = 0;
        int n = 0;
        for (const auto &c : chips) {
            if (total + widthOf(c) > free.width() - 24) break;
            total += widthOf(c) + 6, ++n;
        }
        double x = free.left() + (free.width() - total) / 2;
        for (int i = 0; i < n; ++i) {
            const auto &[label, value, colour] = chips[i];
            const double w = widthOf(chips[i]);
            glassRect(p, QRectF(x, 14, w - 1, 28));
            p.setFont(ui(8.5, 500));
            p.setPen(kDim);
            const double lw = QFontMetricsF(p.font()).horizontalAdvance(label.toUpper());
            p.drawText(QRectF(x + 10, 14, lw + 1, 28), Qt::AlignVCenter | Qt::AlignLeft, label.toUpper());
            p.setPen(QPen(QColor(255, 255, 255, 40), 1));
            p.drawLine(QPointF(std::round(x + 18 + lw) + 0.5, 21), QPointF(std::round(x + 18 + lw) + 0.5, 35));
            p.setFont(ui(9.5, 500));
            p.setPen(colour);
            p.drawText(QRectF(x + 26 + lw, 14, w - lw - 26, 28), Qt::AlignVCenter | Qt::AlignLeft, value);
            x += w + 6;
        }
    }
    // scale bar, drawn as a ruler with ticks
    const double target = 120.0 / scale_;
    const double len = niceStep(target);
    const double px = len * scale_;
    const QRectF fr = freeRect();
    const QPointF r0(std::round(fr.right() - 28 - px) + 0.5, std::round(height() - (controls_ ? controls_->height() + 30 : 18)) + 0.5);
    p.setPen(QPen(alpha(kBone, 210), 1));
    p.drawLine(r0, r0 + QPointF(px, 0));
    for (int i = 0; i <= 10; ++i) {
        const double h = i % 5 == 0 ? 7 : 3.5;
        p.drawLine(r0 + QPointF(px * i / 10.0, 0), r0 + QPointF(px * i / 10.0, -h));
    }
    p.setFont(ui(9, 500));
    p.drawText(QRectF(r0.x(), r0.y() - 24, px, 14), Qt::AlignCenter, len >= 1000 ? QStringLiteral("%1 km").arg(len / 1000) : QStringLiteral("%1 m").arg(len));
}

void MapView::wheelEvent(QWheelEvent *e) {
    const QPointF at = e->position();
    const QPointF w = toWorld(at);
    scale_ = std::clamp(scale_ * std::pow(1.0015, e->angleDelta().y()), 0.02, 20.0);
    offset_ = at - QPointF(w.x() * scale_, -w.y() * scale_);
    fitted_ = userView_ = true;
    update();
}

int MapView::droneAt(const QPointF &screen) const {
    int best = -1;
    double bestD = 20.0;  // pixels
    for (const QJsonValue &dv : frame_.value(QStringLiteral("d")).toArray()) {
        const QJsonObject d = dv.toObject();
        const QPointF w = dronePos(d);
        if (std::isnan(w.x())) continue;
        const double dist = QLineF(toScreen(w.x(), w.y()), screen).length();
        if (dist < bestD) bestD = dist, best = d.value(QStringLiteral("id")).toInt();
    }
    return best;
}

void MapView::mousePressEvent(QMouseEvent *e) {
    if (e->button() == Qt::RightButton) {
        const QPointF w = toWorld(e->position());
        setPicked(w);
        emit pointPicked(w);
        return;
    }
    moved_ = false;
    if ((e->modifiers() & Qt::ShiftModifier) && droneAt(e->position()) < 0) {  // box select
        boxing_ = true;
        boxFrom_ = cursor_ = e->position();
        return;
    }
    dragging_ = true;
    dragFrom_ = e->position();
}

void MapView::mouseMoveEvent(QMouseEvent *e) {
    cursor_ = e->position();
    hasCursor_ = true;
    if (dragging_) {
        const QPointF d = e->position() - dragFrom_;
        if (d.manhattanLength() > 3) moved_ = true;
        if (moved_) {
            offset_ += d;
            userView_ = true;
            dragFrom_ = e->position();
        }
    }
    update();
}

void MapView::mouseReleaseEvent(QMouseEvent *e) {
    if (boxing_) {
        boxing_ = false;
        const QRectF box = QRectF(boxFrom_, e->position()).normalized();
        QSet<int> ids = (e->modifiers() & Qt::ControlModifier) ? selected_ : QSet<int>();
        for (const QJsonValue &dv : frame_.value(QStringLiteral("d")).toArray()) {
            const QJsonObject d = dv.toObject();
            const QPointF w = dronePos(d);
            if (!std::isnan(w.x()) && box.contains(toScreen(w.x(), w.y()))) ids.insert(d.value(QStringLiteral("id")).toInt());
        }
        selected_ = ids;
        emit selectionChanged(selected_);
        update();
        return;
    }
    dragging_ = false;
    if (moved_ || e->button() != Qt::LeftButton) return;
    if (rulerOn_) {
        const QPointF w = toWorld(e->position());
        if (rulerPoints_ == 1) {
            rulerB_ = w;
            rulerPoints_ = 2;
        } else {
            rulerA_ = w;
            rulerPoints_ = 1;
        }
        update();
        return;
    }
    const int id = droneAt(e->position());
    if (id < 0) return;
    if (e->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier)) {
        if (!selected_.remove(id)) selected_.insert(id);
    } else {
        selected_ = {id};
    }
    emit selectionChanged(selected_);
    update();
}

void MapView::keyPressEvent(QKeyEvent *e) {
    if (e->key() != Qt::Key_Escape) return QWidget::keyPressEvent(e);
    if (rulerPoints_) {
        rulerPoints_ = 0;
    } else {
        selected_.clear();
        emit selectionChanged(selected_);
    }
    update();
}
