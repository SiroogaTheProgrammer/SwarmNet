#include "MapView.h"

#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>
#include <cmath>

namespace {
const QColor kBg(14, 22, 31), kGrid(30, 45, 60), kSector(70, 110, 140), kText(190, 205, 220);
const QColor kDrone[] = {QColor(77, 171, 247), QColor(61, 220, 132), QColor(255, 179, 71), QColor(255, 107, 214),
                         QColor(176, 132, 255), QColor(255, 225, 77), QColor(77, 225, 214), QColor(255, 128, 128)};
const QColor kLevel[] = {QColor(61, 220, 132), QColor(255, 179, 71), QColor(255, 77, 94)};
QRectF box(const QJsonArray &b) { return QRectF(QPointF(b[0].toDouble(), b[1].toDouble()), QPointF(b[2].toDouble(), b[3].toDouble())); }
}  // namespace

MapView::MapView(QWidget *parent) : QWidget(parent) {
    setMinimumSize(480, 360);
    setMouseTracking(false);
    setAutoFillBackground(false);
}

void MapView::setStatic(const QJsonObject &meta, const QJsonObject &stat) {
    meta_ = meta;
    static_ = stat;
    fitted_ = false;
    fit();
}

void MapView::setFrame(const QJsonObject &frame) {
    frame_ = frame;
    update();
}

QPointF MapView::toScreen(double x, double y) const { return {offset_.x() + x * scale_, offset_.y() - y * scale_}; }

QPointF MapView::toWorld(const QPointF &s) const {
    return {(s.x() - offset_.x()) / scale_, (offset_.y() - s.y()) / scale_};
}

void MapView::fit() {
    const QJsonArray a = meta_.value(QStringLiteral("area")).toArray();
    if (a.size() != 4 || width() < 10) return;
    const double w = a[2].toDouble() - a[0].toDouble(), h = a[3].toDouble() - a[1].toDouble();
    scale_ = 0.9 * std::min(width() / w, height() / h);
    offset_ = QPointF((width() - w * scale_) / 2 - a[0].toDouble() * scale_,
                      (height() + h * scale_) / 2 + a[1].toDouble() * scale_);
    fitted_ = true;
    update();
}

void MapView::resizeEvent(QResizeEvent *) {
    if (!fitted_) fit();
}

QPointF MapView::dronePos(const QJsonObject &d) const {
    if (truth_) return {d.value(QStringLiteral("tx")).toDouble(), d.value(QStringLiteral("ty")).toDouble()};
    if (d.value(QStringLiteral("gx")).isNull()) return {qQNaN(), qQNaN()};
    return {d.value(QStringLiteral("gx")).toDouble(), d.value(QStringLiteral("gy")).toDouble()};
}

void MapView::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), kBg);
    const QJsonArray area = meta_.value(QStringLiteral("area")).toArray();
    if (area.size() != 4) {
        p.setPen(kText);
        p.drawText(rect(), Qt::AlignCenter, tr("Not connected. Start or connect to a backend."));
        return;
    }
    // 100 m grid
    p.setPen(QPen(kGrid, 1));
    for (double x = std::floor(area[0].toDouble() / 100) * 100; x <= area[2].toDouble(); x += 100)
        p.drawLine(toScreen(x, area[1].toDouble()), toScreen(x, area[3].toDouble()));
    for (double y = std::floor(area[1].toDouble() / 100) * 100; y <= area[3].toDouble(); y += 100)
        p.drawLine(toScreen(area[0].toDouble(), y), toScreen(area[2].toDouble(), y));

    auto rectOf = [this](const QRectF &w) { return QRectF(toScreen(w.left(), w.bottom()), toScreen(w.right(), w.top())).normalized(); };
    for (const QJsonValue &z : static_.value(QStringLiteral("terrain")).toArray()) {
        const QJsonObject o = z.toObject();
        const bool water = o.value(QStringLiteral("kind")).toString() == QStringLiteral("featureless");
        p.fillRect(rectOf(box(o.value(QStringLiteral("box")).toArray())), water ? QColor(30, 70, 110, 140) : QColor(90, 80, 40, 100));
    }
    p.setPen(QPen(kSector, 1, Qt::DashLine));
    for (const QJsonValue &sv : static_.value(QStringLiteral("sectors")).toArray()) {
        const QJsonObject s = sv.toObject();
        const QRectF r = rectOf(box(s.value(QStringLiteral("box")).toArray()));
        p.drawRect(r);
        p.drawText(r.adjusted(6, 4, 0, 0), Qt::AlignLeft | Qt::AlignTop, QStringLiteral("S%1").arg(s.value(QStringLiteral("id")).toInt()));
    }
    const QJsonArray ground = meta_.value(QStringLiteral("ground")).toArray();
    if (ground.size() == 2) {
        const QPointF g = toScreen(ground[0].toDouble(), ground[1].toDouble());
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(220, 220, 220));
        p.drawRect(QRectF(g - QPointF(6, 6), QSizeF(12, 12)));
        p.setPen(kText);
        p.drawText(g + QPointF(9, -8), tr("ground station"));
    }
    if (truth_) {  // simulation truth: threats, emitters, intruders
        for (const QJsonValue &jv : static_.value(QStringLiteral("jammers")).toArray()) {
            const QJsonObject j = jv.toObject();
            const QPointF c = toScreen(j.value(QStringLiteral("x")).toDouble(), j.value(QStringLiteral("y")).toDouble());
            const double r = j.value(QStringLiteral("radius")).toDouble() * scale_;
            p.setPen(QPen(QColor(255, 77, 94), 1.5, Qt::DashLine));
            p.setBrush(QColor(255, 77, 94, 25));
            p.drawEllipse(c, r, r);
            p.drawText(c + QPointF(6, -6), tr("JAMMER (truth)"));
        }
        for (const QJsonValue &sv : static_.value(QStringLiteral("spoofers")).toArray()) {
            const QJsonObject s = sv.toObject();
            const QPointF c = toScreen(s.value(QStringLiteral("x")).toDouble(), s.value(QStringLiteral("y")).toDouble());
            const double r = s.value(QStringLiteral("radius")).toDouble() * scale_;
            p.setPen(QPen(QColor(199, 125, 255), 1.5, Qt::DashLine));
            p.setBrush(QColor(199, 125, 255, 25));
            p.drawEllipse(c, r, r);
            p.drawText(c + QPointF(6, -6), tr("SPOOFER (truth)"));
        }
        p.setPen(Qt::NoPen);
        for (const QJsonValue &ev : static_.value(QStringLiteral("emitters")).toArray()) {
            const QJsonObject e = ev.toObject();
            const QPointF c = toScreen(e.value(QStringLiteral("x")).toDouble(), e.value(QStringLiteral("y")).toDouble());
            p.setBrush(QColor(77, 225, 214));
            p.drawRect(QRectF(c - QPointF(3, 3), QSizeF(6, 6)));
        }
        p.setBrush(QColor(255, 77, 94));
        for (const QJsonValue &iv : frame_.value(QStringLiteral("i")).toArray()) {
            const QJsonArray a = iv.toArray();
            const QPointF c = toScreen(a[0].toDouble(), a[1].toDouble());
            QPainterPath diamond;
            diamond.moveTo(c + QPointF(0, -6));
            diamond.lineTo(c + QPointF(6, 0));
            diamond.lineTo(c + QPointF(0, 6));
            diamond.lineTo(c + QPointF(-6, 0));
            diamond.closeSubpath();
            p.drawPath(diamond);
        }
    }
    // radio links
    QHash<int, QPointF> where;
    const QJsonArray drones = frame_.value(QStringLiteral("d")).toArray();
    for (const QJsonValue &dv : drones) {
        const QJsonObject d = dv.toObject();
        where.insert(d.value(QStringLiteral("id")).toInt(), dronePos(d));
    }
    if (ground.size() == 2) where.insert(0, QPointF(ground[0].toDouble(), ground[1].toDouble()));
    p.setPen(QPen(QColor(80, 140, 190, 90), 1));
    for (const QJsonValue &ev : frame_.value(QStringLiteral("e")).toArray()) {
        const QJsonArray e = ev.toArray();
        const QPointF a = where.value(e[0].toInt(), {qQNaN(), qQNaN()}), b = where.value(e[1].toInt(), {qQNaN(), qQNaN()});
        if (!std::isnan(a.x()) && !std::isnan(b.x())) p.drawLine(toScreen(a.x(), a.y()), toScreen(b.x(), b.y()));
    }
    // fused estimates from the ground station
    for (const QJsonValue &ev : frame_.value(QStringLiteral("est")).toArray()) {
        const QJsonObject e = ev.toObject();
        const QString kind = e.value(QStringLiteral("kind")).toString();
        const QPointF c = toScreen(e.value(QStringLiteral("x")).toDouble(), e.value(QStringLiteral("y")).toDouble());
        const double s = e.value(QStringLiteral("s")).toDouble() * scale_;
        QColor col = kind == QStringLiteral("gnss.jammer") ? QColor(255, 138, 60)
                     : kind == QStringLiteral("gnss.spoof_zone") ? QColor(199, 125, 255)
                     : kind == QStringLiteral("rf.emitter") ? QColor(77, 225, 214)
                     : QColor(255, 225, 77);
        p.setPen(QPen(col, 1.5, s > 150 ? Qt::DashLine : Qt::SolidLine));
        // a very uncertain estimate is drawn as an outline only, so it does not flood the map
        p.setBrush(s > 150 ? QBrush(Qt::NoBrush) : QBrush(QColor(col.red(), col.green(), col.blue(), 30)));
        if (kind != QStringLiteral("uav.track")) p.drawEllipse(c, s, s);
        p.drawLine(c - QPointF(7, 0), c + QPointF(7, 0));
        p.drawLine(c - QPointF(0, 7), c + QPointF(0, 7));
        const QString tag = kind == QStringLiteral("uav.track") ? QStringLiteral("T") : kind == QStringLiteral("rf.emitter") ? QStringLiteral("E") : QStringLiteral("#");
        p.drawText(c + QPointF(8, 14), QStringLiteral("%1%2 ±%3 m").arg(tag).arg(e.value(QStringLiteral("id")).toInt()).arg(qRound(e.value(QStringLiteral("s")).toDouble())));
    }
    // drones
    for (const QJsonValue &dv : drones) {
        const QJsonObject d = dv.toObject();
        const int id = d.value(QStringLiteral("id")).toInt();
        const QPointF w = dronePos(d);
        if (std::isnan(w.x())) continue;
        const QPointF c = toScreen(w.x(), w.y());
        const bool alive = d.value(QStringLiteral("alive")).toInt() == 1;
        const QColor col = alive ? kDrone[(id - 1) % 8] : QColor(90, 90, 90);
        if (truth_) {  // the drone's own estimate, joined to the truth
            const QPointF est = toScreen(d.value(QStringLiteral("ex")).toDouble(), d.value(QStringLiteral("ey")).toDouble());
            p.setPen(QPen(col, 1, Qt::DotLine));
            p.drawLine(c, est);
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(est, 4, 4);
        }
        if (id == selected_) {
            p.setPen(QPen(Qt::white, 2));
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(c, 13, 13);
        }
        p.setPen(QPen(kLevel[std::clamp(d.value(QStringLiteral("lvl")).toInt(), 0, 2)], 2));
        p.setBrush(col);
        p.drawEllipse(c, 7, 7);
        p.setPen(kText);
        QString label = QStringLiteral("D%1").arg(id);
        if (d.value(QStringLiteral("lead")).toInt() && d.value(QStringLiteral("quorum")).toInt()) label += QStringLiteral(" ★");
        if (d.value(QStringLiteral("liar")).toBool()) label += tr(" LIAR");
        p.drawText(c + QPointF(10, -8), label);
    }
    if (hasPicked_) {
        const QPointF c = toScreen(picked_.x(), picked_.y());
        p.setPen(QPen(QColor(255, 255, 255), 1.5, Qt::DashLine));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(c, 10, 10);
    }
    p.setPen(kText);
    p.drawText(QRectF(8, 6, width() - 16, 20), Qt::AlignLeft,
               truth_ ? tr("SIMULATION TRUTH · t=%1 s").arg(frame_.value(QStringLiteral("t")).toDouble(), 0, 'f', 1)
                      : tr("GROUND PICTURE · t=%1 s").arg(frame_.value(QStringLiteral("t")).toDouble(), 0, 'f', 1));
}

void MapView::wheelEvent(QWheelEvent *e) {
    const QPointF at = e->position();
    const QPointF w = toWorld(at);
    scale_ *= std::pow(1.0015, e->angleDelta().y());
    scale_ = std::clamp(scale_, 0.02, 20.0);
    offset_ = at - QPointF(w.x() * scale_, -w.y() * scale_);
    fitted_ = true;
    update();
}

void MapView::mousePressEvent(QMouseEvent *e) {
    if (e->button() == Qt::RightButton) {
        const QPointF w = toWorld(e->position());
        setPicked(w);
        emit pointPicked(w);
        return;
    }
    dragging_ = true;
    moved_ = false;
    dragFrom_ = e->position();
}

void MapView::mouseMoveEvent(QMouseEvent *e) {
    if (!dragging_) return;
    const QPointF d = e->position() - dragFrom_;
    if (d.manhattanLength() > 3) moved_ = true;
    offset_ += d;
    dragFrom_ = e->position();
    update();
}

void MapView::mouseReleaseEvent(QMouseEvent *e) {
    dragging_ = false;
    if (moved_) return;
    int best = -1;
    double bestD = 18.0;  // pixels
    for (const QJsonValue &dv : frame_.value(QStringLiteral("d")).toArray()) {
        const QJsonObject d = dv.toObject();
        const QPointF w = dronePos(d);
        if (std::isnan(w.x())) continue;
        const double dist = QLineF(toScreen(w.x(), w.y()), e->position()).length();
        if (dist < bestD) bestD = dist, best = d.value(QStringLiteral("id")).toInt();
    }
    if (best >= 0) {
        selected_ = best;
        emit droneClicked(best);
        update();
    }
}
