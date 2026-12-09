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
QColor alpha(QColor c, int a) {
    c.setAlpha(a);
    return c;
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
    controls_ = new QWidget(this);
    auto *lay = new QVBoxLayout(controls_);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(4);
    auto add = [&](const QString &text, const QString &tip) {
        auto *b = new QToolButton;
        b->setText(text);
        b->setToolTip(tip);
        b->setObjectName(QStringLiteral("mapControl"));
        b->setFocusPolicy(Qt::NoFocus);
        b->setFixedWidth(64);
        lay->addWidget(b);
        return b;
    };
    connect(add(QStringLiteral("+"), tr("Zoom in (wheel)")), &QToolButton::clicked, this, [this]() { zoomBy(1.4); });
    connect(add(QStringLiteral("−"), tr("Zoom out (wheel)")), &QToolButton::clicked, this, [this]() { zoomBy(1 / 1.4); });
    connect(add(tr("FIT"), tr("Fit the operating area (double-click)")), &QToolButton::clicked, this, [this]() {
        userView_ = false;
        fit();
    });
    rulerBtn_ = add(tr("RULER"), tr("Measure distance and bearing: click a start, click an end (R, Esc clears)"));
    rulerBtn_->setCheckable(true);
    rulerBtn_->setShortcut(QKeySequence(Qt::Key_R));
    connect(rulerBtn_, &QToolButton::toggled, this, [this](bool on) {
        rulerOn_ = on;
        rulerPoints_ = 0;
        update();
    });
    auto *layers = add(tr("LAYERS"), tr("Imagery and overlays"));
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
            update();
        });
    };
    toggle(tr("RADIO LINKS"), &showLinks_);
    toggle(tr("THREATS AND TRACKS"), &showEstimates_);
    toggle(tr("GRID"), &showGrid_);
    layers->setMenu(menu);
    layers->setPopupMode(QToolButton::InstantPopup);
    controls_->adjustSize();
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
    scale_ = 0.88 * std::min(width() / w, height() / h);
    offset_ = QPointF((width() - w * scale_) / 2 - a[0].toDouble() * scale_,
                      (height() + h * scale_) / 2 + a[1].toDouble() * scale_);
    fitted_ = true;
    update();
}

void MapView::resizeEvent(QResizeEvent *) {
    if (!fitted_ || !userView_) fit();  // keep the area fitted until the operator pans or zooms
    controls_->move(width() - controls_->width() - 12, 12);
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
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), kDeep);
    const QJsonArray area = meta_.value(QStringLiteral("area")).toArray();
    if (area.size() != 4) {
        p.setPen(kDim);
        p.setFont(mono(11));
        p.drawText(rect(), Qt::AlignCenter, tr("NO PICTURE YET\n\nStart a scenario in the Simulator area, then log in."));
        return;
    }
    drawImagery(p);
    if (showGrid_) drawGraticule(p);
    auto rectOf = [this](const QRectF &w) {
        return QRectF(toScreen(w.left(), w.bottom()), toScreen(w.right(), w.top())).normalized();
    };
    // operating area
    p.setPen(QPen(alpha(kBone, 60), 1, Qt::DashLine));
    p.setBrush(Qt::NoBrush);
    p.drawRect(rectOf(QRectF(QPointF(area[0].toDouble(), area[1].toDouble()), QPointF(area[2].toDouble(), area[3].toDouble()))));

    // terrain where map-matching cannot help: hatched
    for (const QJsonValue &z : static_.value(QStringLiteral("terrain")).toArray()) {
        const QJsonObject o = z.toObject();
        const QRectF r = rectOf(box(o.value(QStringLiteral("box")).toArray()));
        QBrush hatch(alpha(kBone, 34), o.value(QStringLiteral("kind")).toString() == QStringLiteral("featureless")
                                           ? Qt::BDiagPattern : Qt::Dense7Pattern);
        p.fillRect(r, alpha(kPanel, 200));
        p.fillRect(r, hatch);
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
        // friendly installation: a solid lime block
        p.setPen(Qt::NoPen);
        p.setBrush(kAcid);
        p.drawRect(QRectF(gs - QPointF(9, 9), QSizeF(18, 18)));
        p.setFont(mono(9.5, 500));
        p.setPen(kVoid);
        p.drawText(QRectF(gs - QPointF(9, 9), QSizeF(18, 18)), Qt::AlignCenter, QStringLiteral("GS"));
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
            p.setFont(mono(9.5, 500));
            p.drawText(c + QPointF(11, -6), name);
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
    p.setPen(QPen(alpha(kBone, 40), 1, Qt::DashLine));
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
        p.setFont(mono(9.5, 500));
        p.drawText(c + QPointF(10, -4), tag);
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
        if (onWing && d.contains(QStringLiteral("hdg"))) {
            p.setPen(QPen(edge, 2.2, Qt::SolidLine, Qt::RoundCap));
            p.setBrush(Qt::NoBrush);
            p.drawPath(planePath(c, 10, d.value(QStringLiteral("hdg")).toDouble()));
        } else {
            p.setPen(QPen(edge, 1.8));
            p.setBrush(alpha(alive ? kBone : kDim, alive ? 45 : 20));
            p.drawPath(domePath(c, 9));
        }
        if (!alive) {
            p.setPen(QPen(kHostile, 1.6));
            p.drawLine(c + QPointF(-6, -6), c + QPointF(6, 6));
            p.drawLine(c + QPointF(-6, 6), c + QPointF(6, -6));
        }
        p.setFont(mono(9.5, 500));
        p.setPen(alive ? kBone : kDim);
        QString label = QStringLiteral("D%1").arg(id);
        if (d.value(QStringLiteral("lead")).toInt() && d.value(QStringLiteral("quorum")).toInt()) label += QStringLiteral(" ★");
        p.drawText(c + QPointF(-12, 22), label);
        if (d.value(QStringLiteral("liar")).toBool()) {
            p.setPen(kHostile);
            p.setFont(mono(9.5, 500));
            p.drawText(c + QPointF(14, -6), tr("QUARANTINED"));
        }
        if (selected_.contains(id)) chosen.append({c, d});
    }
    for (const auto &[at, d] : chosen) {  // targeting brackets on every selected drone
        const double r = 17;
        p.setPen(QPen(kAcid, 2));
        for (int sx : {-1, 1})
            for (int sy : {-1, 1}) {
                const QPointF k = at + QPointF(sx * r, sy * r);
                p.drawLine(k, k - QPointF(sx * 6, 0));
                p.drawLine(k, k - QPointF(0, sy * 6));
            }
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
        p.setFont(mono(9));
        p.drawText(c + QPointF(12, 18), QStringLiteral("%1 E  %2 N").arg(qRound(picked_.x())).arg(qRound(picked_.y())));
    }
    drawRuler(p);
    drawInstruments(p);
}

void MapView::drawCallout(QPainter &p, const QPointF &at, const QJsonObject &d) {
    static const char *kNav[] = {"NOMINAL", "DEGRADED", "LOST"};
    const QStringList lines{
        QStringLiteral("D%1  %2").arg(d.value(QStringLiteral("id")).toInt()).arg(QString::fromLatin1(kNav[std::clamp(d.value(QStringLiteral("lvl")).toInt(), 0, 2)])),
        QStringLiteral("BAT %1%   ±%2M").arg(qRound(d.value(QStringLiteral("bat")).toDouble() * 100))
            .arg(d.value(QStringLiteral("sig")).toDouble(), 0, 'f', 1),
    };
    p.setFont(mono(9.5));
    const QFontMetrics fm(p.font());
    int w = 0;
    for (const QString &l : lines) w = std::max(w, fm.horizontalAdvance(l));
    const QSizeF size(w + 16, lines.size() * (fm.height() + 1) + 10);
    const bool left = at.x() + 26 + size.width() > width() - 8;  // flip to stay on screen
    QRectF box(left ? at + QPointF(-26 - size.width(), -22) : at + QPointF(26, -22), size);
    box.moveTop(std::clamp(box.top(), 8.0, height() - size.height() - 8.0));
    p.setPen(QPen(kAcid, 1));
    p.drawLine(at + QPointF(left ? -18 : 18, -10), (left ? box.topRight() : box.topLeft()) + QPointF(0, 10));
    p.setBrush(alpha(kVoid, 240));
    p.drawRect(box);
    p.fillRect(QRectF(box.topLeft(), QSizeF(box.width(), 3)), kAcid);
    p.setPen(kBone);
    for (int i = 0; i < lines.size(); ++i)
        p.drawText(box.topLeft() + QPointF(8, 6 + fm.ascent() + i * (fm.height() + 1)), lines[i]);
}

void MapView::drawRuler(QPainter &p) {
    if (!rulerOn_ || rulerPoints_ == 0) return;
    const QPointF b = rulerPoints_ == 2 ? rulerB_ : toWorld(cursor_);
    const QPointF sa = toScreen(rulerA_.x(), rulerA_.y()), sb = toScreen(b.x(), b.y());
    const double dx = b.x() - rulerA_.x(), dy = b.y() - rulerA_.y();
    const double dist = std::hypot(dx, dy);
    const double bearing = std::fmod(std::atan2(dx, dy) * 180.0 / M_PI + 360.0, 360.0);  // from north, clockwise
    p.setPen(QPen(kBone, 1.4, Qt::DashLine));
    p.drawLine(sa, sb);
    p.setPen(Qt::NoPen);
    p.setBrush(kBone);
    p.drawEllipse(sa, 3, 3);
    p.drawEllipse(sb, 3, 3);
    const QString text = QStringLiteral("%1   %2°").arg(dist >= 1000 ? QStringLiteral("%1 KM").arg(dist / 1000, 0, 'f', 2)
                                                                     : QStringLiteral("%1 M").arg(qRound(dist)))
                             .arg(qRound(bearing) % 360, 3, 10, QLatin1Char('0'));
    p.setFont(mono(10, 500));
    const QFontMetrics fm(p.font());
    const QRectF box(sb + QPointF(12, -28), QSizeF(fm.horizontalAdvance(text) + 14, fm.height() + 8));
    p.fillRect(box, alpha(kVoid, 230));
    p.setPen(QPen(kBone, 1));
    p.drawRect(box);
    p.drawText(box, Qt::AlignCenter, text);
}

void MapView::drawInstruments(QPainter &p) {
    if (imagery_ == Imagery::Satellite) {
        p.setFont(mono(9.5));
        p.setPen(alpha(kBone, 150));
        p.drawText(QPointF(14, height() - 32), SatelliteTiles::attribution());
    }
    // mode tag: truth carries hazard stripes so nobody mistakes it for operator data
    p.setFont(mono(10, 500));
    const QString mode = tr("[ SIMULATION TRUTH ]");
    const QFontMetrics fmm(p.font());
    const QRectF tag(12, 10, fmm.horizontalAdvance(mode) + 16, 22);
    if (truth_) {
        p.save();
        p.setClipRect(tag);
        p.fillRect(tag, kSignal);
        p.setPen(Qt::NoPen);
        p.setBrush(alpha(kVoid, 70));
        for (double x = tag.left() - 22; x < tag.right(); x += 12) {
            QPolygonF st;
            st << QPointF(x, tag.bottom()) << QPointF(x + 6, tag.bottom()) << QPointF(x + 28, tag.top()) << QPointF(x + 22, tag.top());
            p.drawPolygon(st);
        }
        p.restore();
        p.setPen(kVoid);
        p.drawText(tag, Qt::AlignCenter, mode);
    }
    // cursor readout
    if (hasCursor_) {
        const QPointF w = toWorld(cursor_);
        p.setFont(mono(8.5));
        p.setPen(kDim);
        p.drawText(QPointF(14, height() - 12), QStringLiteral("X %1   Y %2").arg(qRound(w.x()), 5).arg(qRound(w.y()), 5));
    }
    // scale bar
    const double target = 120.0 / scale_;
    const double len = niceStep(target);
    const double px = len * scale_;
    const QPointF r0(width() - 24 - px, height() - 18);
    p.setPen(QPen(kBone, 1.4));
    p.drawLine(r0, r0 + QPointF(px, 0));
    p.drawLine(r0, r0 - QPointF(0, 5));
    p.drawLine(r0 + QPointF(px, 0), r0 + QPointF(px, -5));
    p.setFont(mono(9.5));
    p.drawText(QRectF(r0.x(), r0.y() - 20, px, 14), Qt::AlignCenter, len >= 1000 ? QStringLiteral("%1KM").arg(len / 1000) : QStringLiteral("%1M").arg(len));
    // scanlines: a faint CRT texture over the whole display
    p.setPen(QPen(QColor(0, 0, 0, 55), 1));
    for (int y = 0; y < height(); y += 3) p.drawLine(0, y, width(), y);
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
