#include "Figures.h"

#include "Theme.h"

#include <QPainter>
#include <QPainterPath>
#include <cmath>

using namespace theme;

namespace {
double niceStep(double range, int ticks) {
    const double raw = range / std::max(1, ticks);
    const double p = std::pow(10.0, std::floor(std::log10(raw)));
    for (double m : {1.0, 2.0, 2.5, 5.0, 10.0})
        if (m * p >= raw) return m * p;
    return 10 * p;
}
QString num(double v) {
    if (std::abs(v) >= 100 || v == std::floor(v)) return QString::number(v, 'f', 0);
    return QString::number(v, 'g', 3);
}
}  // namespace

// ---------------------------------------------------------------- chart
ChartView::ChartView(QWidget *parent) : QWidget(parent) {
    setMinimumSize(220, 130);
    setAttribute(Qt::WA_TranslucentBackground);
}

void ChartView::setLabels(const QString &title, const QString &xLabel, const QString &yLabel) {
    title_ = title, xLabel_ = xLabel, yLabel_ = yLabel;
    update();
}

void ChartView::clear() {
    series_.clear();
    markers_.clear();
    update();
}

void ChartView::addSeries(const QString &name, const QList<QPointF> &points, const QColor &color) {
    series_.append({name, points, color});
    update();
}

void ChartView::addMarker(double x, const QString &label, const QColor &color) {
    markers_.append({x, label, color});
    update();
}

void ChartView::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    paintGlass(p, this, panelPath(r, kRadiusCard));
    p.setFont(ui(10.5, 600));
    p.setPen(kBone);
    p.drawText(QRectF(16, 10, width() - 32, 20), Qt::AlignLeft | Qt::AlignVCenter, humanizeLabel(title_));
    double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
    for (const Series &s : series_)
        for (const QPointF &pt : s.pts) {
            if (!std::isfinite(pt.y())) continue;
            x0 = std::min(x0, pt.x()), x1 = std::max(x1, pt.x());
            y0 = std::min(y0, pt.y()), y1 = std::max(y1, pt.y());
        }
    const QRectF plot(58, 34, width() - 76, height() - 74);
    if (x1 <= x0 || plot.width() < 40 || plot.height() < 40) {
        p.setPen(kDim);
        p.setFont(ui(10));
        p.drawText(plot, Qt::AlignCenter, tr("NO DATA"));
        return;
    }
    if (y1 - y0 < 1e-9) y0 -= 1, y1 += 1;
    const double ys = niceStep(y1 - y0, 5), xs = niceStep(x1 - x0, 6);
    y0 = std::floor(y0 / ys) * ys, y1 = std::ceil(y1 / ys) * ys;
    auto map = [&](double x, double y) {
        return QPointF(plot.left() + (x - x0) / (x1 - x0) * plot.width(), plot.bottom() - (y - y0) / (y1 - y0) * plot.height());
    };
    p.setFont(ui(8.5));
    // the grid is "+" marks at the intersections; the axes are rulers with minor ticks
    const double gx0 = std::ceil(x0 / xs) * xs;
    p.setPen(QPen(alpha(kBone, 55), 1));
    for (double y = y0; y <= y1 + ys / 2; y += ys)
        for (double x = gx0; x <= x1 + 1e-9; x += xs) {
            const QPointF k = map(x, y);
            p.drawLine(k - QPointF(3, 0), k + QPointF(3, 0));
            p.drawLine(k - QPointF(0, 3), k + QPointF(0, 3));
        }
    p.setPen(QPen(alpha(kBone, 150), 1));
    p.drawLine(plot.bottomLeft(), plot.bottomRight());
    p.drawLine(plot.bottomLeft(), plot.topLeft());
    for (double y = y0; y <= y1 + ys / 2; y += ys) {
        const QPointF a = map(x0, y);
        p.setPen(QPen(alpha(kBone, 150), 1));
        p.drawLine(a, a - QPointF(6, 0));
        if (y + ys <= y1 + ys / 2)
            for (int i = 1; i < 5; ++i) {
                const QPointF m = map(x0, y + ys * i / 5.0);
                p.drawLine(m, m - QPointF(3, 0));
            }
        p.setPen(kDim);
        p.drawText(QRectF(4, a.y() - 8, plot.left() - 14, 16), Qt::AlignRight | Qt::AlignVCenter, num(y));
    }
    for (double x = gx0; x <= x1 + 1e-9; x += xs) {
        const QPointF a = map(x, y0);
        p.setPen(QPen(alpha(kBone, 150), 1));
        p.drawLine(a, a + QPointF(0, 6));
        for (int i = 1; i < 5; ++i) {
            const double xm = x + xs * i / 5.0;
            if (xm > x1) break;
            const QPointF m = map(xm, y0);
            p.drawLine(m, m + QPointF(0, 3));
        }
        p.setPen(kDim);
        p.drawText(QRectF(a.x() - 30, plot.bottom() + 7, 60, 14), Qt::AlignCenter, num(x));
    }
    p.setPen(kDim);
    p.drawText(QRectF(plot.left(), height() - 22, plot.width(), 16), Qt::AlignCenter, humanizeLabel(xLabel_));
    p.save();
    p.translate(14, plot.center().y());
    p.rotate(-90);
    p.drawText(QRectF(-plot.height() / 2, -8, plot.height(), 16), Qt::AlignCenter, humanizeLabel(yLabel_));
    p.restore();
    p.setClipRect(plot.adjusted(-2, -2, 2, 2));
    if (y0 < 0 && y1 > 0) {  // zero line
        p.setPen(QPen(alpha(kBone, 70), 1));
        p.drawLine(map(x0, 0), map(x1, 0));
    }
    for (const Marker &m : markers_) {
        if (m.x < x0 || m.x > x1) continue;
        p.setPen(QPen(m.color, 1, Qt::DashLine));
        p.drawLine(map(m.x, y0), map(m.x, y1));
        p.setFont(ui(8.5));
        p.drawText(map(m.x, y1) + QPointF(4, 12), m.label);
    }
    for (const Series &s : series_) {
        QPainterPath path;
        bool started = false;
        for (const QPointF &pt : s.pts) {
            if (!std::isfinite(pt.y())) continue;
            const QPointF q = map(pt.x(), pt.y());
            if (!started) path.moveTo(q), started = true;
            else path.lineTo(q);
        }
        if (&s == &series_.first() && started) {  // the lead series gets a soft wash down to the axis
            QPainterPath area = path;
            area.lineTo(area.currentPosition().x(), plot.bottom());
            area.lineTo(path.elementAt(0).x, plot.bottom());
            area.closeSubpath();
            QLinearGradient g(plot.topLeft(), plot.bottomLeft());
            g.setColorAt(0, alpha(s.color, 46));
            g.setColorAt(1, alpha(s.color, 0));
            p.fillPath(area, g);
        }
        p.setPen(QPen(s.color, 1.8));
        p.setBrush(Qt::NoBrush);
        p.drawPath(path);
    }
    p.setClipping(false);
    double lx = plot.right();
    p.setFont(ui(8.5));
    for (int i = int(series_.size()) - 1; i >= 0; --i) {  // legend, right-aligned on the title row
        const QString name = humanizeLabel(series_[i].name);
        const double w = QFontMetrics(p.font()).horizontalAdvance(name);
        lx -= w;
        p.setPen(series_[i].color);
        p.drawText(QPointF(lx, 20), name);
        p.fillRect(QRectF(lx - 14, 15, 10, 3), series_[i].color);
        lx -= 26;
    }
}

void fillAeroCharts(const QJsonObject &r, ChartView *power, ChartView *ld, ChartView *lift, ChartView *span) {
    const QJsonObject p = r.value(QStringLiteral("performance")).toObject(), trim = r.value(QStringLiteral("trim")).toObject();
    QList<QPointF> pw, l, cl, cm, spanCl, spanMax;
    for (const QJsonValue &v : r.value(QStringLiteral("curve")).toArray()) {
        const QJsonObject c = v.toObject();
        pw << QPointF(c.value(QStringLiteral("v")).toDouble(), c.value(QStringLiteral("p_elec_w")).toDouble());
        l << QPointF(c.value(QStringLiteral("v")).toDouble(), c.value(QStringLiteral("ld")).toDouble());
    }
    for (const QJsonValue &v : r.value(QStringLiteral("polar")).toArray()) {
        const QJsonObject c = v.toObject();
        cl << QPointF(c.value(QStringLiteral("alpha")).toDouble(), c.value(QStringLiteral("cl")).toDouble());
        cm << QPointF(c.value(QStringLiteral("alpha")).toDouble(), 10 * c.value(QStringLiteral("cm")).toDouble());
    }
    for (const QJsonValue &v : r.value(QStringLiteral("spanwise")).toArray()) {
        const QJsonObject s = v.toObject();
        if (s.value(QStringLiteral("role")).toString() != QStringLiteral("wing")) continue;
        spanCl << QPointF(s.value(QStringLiteral("y")).toDouble(), s.value(QStringLiteral("cl")).toDouble());
        spanMax << QPointF(s.value(QStringLiteral("y")).toDouble(), s.value(QStringLiteral("cl_max")).toDouble());
    }
    auto byX = [](QList<QPointF> &pts) { std::sort(pts.begin(), pts.end(), [](const QPointF &a, const QPointF &b) { return a.x() < b.x(); }); };
    byX(spanCl);
    byX(spanMax);
    if (power) {
        power->clear();
        power->addSeries(QObject::tr("electrical"), pw, kAcid);
        power->addMarker(p.value(QStringLiteral("v_stall")).toDouble(), QObject::tr("STALL"), kSignal);
        power->addMarker(p.value(QStringLiteral("v_loiter")).toDouble(), QObject::tr("LOITER"), kBone);
    }
    if (ld) {
        ld->clear();
        ld->addSeries(QObject::tr("L/D"), l, kBone);
        ld->addMarker(p.value(QStringLiteral("v_best_glide")).toDouble(), QObject::tr("BEST GLIDE"), kAcid);
    }
    if (lift) {
        lift->clear();
        lift->addSeries(QObject::tr("CL"), cl, kAcid);
        lift->addSeries(QObject::tr("Cm×10"), cm, kCyan);
        if (!trim.value(QStringLiteral("alpha_deg")).isNull()) lift->addMarker(trim.value(QStringLiteral("alpha_deg")).toDouble(), QObject::tr("TRIM"), kBone);
    }
    if (span) {
        span->clear();
        span->addSeries(QObject::tr("section cl"), spanCl, kAcid);
        span->addSeries(QObject::tr("stall cl"), spanMax, kSignal);
    }
}

// ---------------------------------------------------------------- planform
PlanformView::PlanformView(QWidget *parent)
    : QWidget(parent), emptyText_(tr("Select a model to view planform")) {
    setMinimumSize(200, 160);
    setAttribute(Qt::WA_TranslucentBackground);
}

void PlanformView::setEmptyText(const QString &text) {
    emptyText_ = text;
    update();
}

void PlanformView::setModel(const QJsonArray &surfaces, double cgX) {
    surfaces_ = surfaces;
    cgX_ = cgX;
    report_ = {};
    update();
}

void PlanformView::setReport(const QJsonObject &report) {
    report_ = report;
    update();
}

void PlanformView::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    const QPainterPath card = panelPath(r, kRadiusCard);
    paintGlass(p, this, card);
    p.save();
    p.setClipPath(card);
    // subtle minimalist dot grid
    p.setPen(Qt::NoPen);
    p.setBrush(alpha(kBone, 24));
    for (int x = 16; x < width() - 8; x += 26)
        for (int y = 16; y < height() - 8; y += 26) p.drawEllipse(QPointF(x, y), 0.9, 0.9);
    if (surfaces_.isEmpty()) {
        p.setPen(kDim);
        p.setFont(ui(10));
        p.drawText(rect().adjusted(24, 24, -24, -24), Qt::AlignCenter | Qt::TextWordWrap, emptyText_);
        p.restore();
        return;
    }

    // each horizontal surface as the four corners of its right half (y, x); top view: nose up
    struct Quad { QPointF le0, le1, te1, te0; bool vertical; QString role; double y; };
    QList<Quad> quads;
    double xmin = 1e9, xmax = -1e9, ymax = 0.1;
    for (const QJsonValue &v : surfaces_) {
        const QJsonObject s = v.toObject();
        const bool vert = s.value(QStringLiteral("vertical")).toBool();
        const bool mirror = s.value(QStringLiteral("mirror")).toBool(true);
        const double x = s.value(QStringLiteral("x")).toDouble(), y = s.value(QStringLiteral("y")).toDouble();
        const double span = s.value(QStringLiteral("span")).toDouble();
        const double cr = s.value(QStringLiteral("root_chord")).toDouble(), ct = s.value(QStringLiteral("tip_chord")).toDouble();
        const double sweep = std::tan(s.value(QStringLiteral("sweep_deg")).toDouble() * M_PI / 180);
        const double dih = std::cos(s.value(QStringLiteral("dihedral_deg")).toDouble() * M_PI / 180);
        const double semi = (mirror && !vert) ? span / 2 : span;
        if (vert) {  // seen from above: a line along the root chord (plus the swept tip)
            quads.append({QPointF(y, x), QPointF(y, x + semi * sweep), QPointF(y, x + semi * sweep + ct), QPointF(y, x + cr), true,
                          s.value(QStringLiteral("role")).toString(), y});
            if (mirror) quads.append({QPointF(-y, x), QPointF(-y, x + semi * sweep), QPointF(-y, x + semi * sweep + ct), QPointF(-y, x + cr), true, QString(), -y});
            xmax = std::max(xmax, x + std::max(cr, semi * sweep + ct));
            xmin = std::min(xmin, x);
            ymax = std::max(ymax, std::abs(y));
            continue;
        }
        const double tipY = y + semi * dih;
        const Quad right{QPointF(y, x), QPointF(tipY, x + semi * sweep), QPointF(tipY, x + semi * sweep + ct), QPointF(y, x + cr), false,
                         s.value(QStringLiteral("role")).toString(), y};
        quads.append(right);
        if (mirror) quads.append({QPointF(-y, x), QPointF(-tipY, x + semi * sweep), QPointF(-tipY, x + semi * sweep + ct), QPointF(-y, x + cr), false, QString(), -y});
        xmin = std::min(xmin, x), xmax = std::max(xmax, std::max(x + cr, x + semi * sweep + ct));
        ymax = std::max(ymax, std::abs(tipY));
    }
    xmin = std::min(xmin, cgX_ - 0.05);
    const double margin = 34;
    const double sc = std::min((width() - 2 * margin) / (2 * ymax), (height() - 2 * margin - 20) / (xmax - xmin));
    const QPointF origin(width() / 2.0, margin + 10 - xmin * sc);
    auto map = [&](double y, double x) { return origin + QPointF(y * sc, x * sc); };
    auto mapQ = [&](const QPointF &yx) { return map(yx.x(), yx.y()); };

    // lattice panels coloured by section lift / section stall lift
    const QJsonArray panels = report_.value(QStringLiteral("panels")).toArray();
    const QJsonArray spanwise = report_.value(QStringLiteral("spanwise")).toArray();
    for (const QJsonValue &pv : panels) {
        const QJsonObject pan = pv.toObject();
        const QJsonObject st = spanwise.at(pan.value(QStringLiteral("strip")).toInt()).toObject();
        if (st.value(QStringLiteral("vertical")).toBool()) continue;
        const QJsonArray c = pan.value(QStringLiteral("corners")).toArray();
        QPolygonF poly;
        for (const QJsonValue &cv : c) {
            const QJsonArray pt = cv.toArray();
            poly << map(pt[1].toDouble(), pt[0].toDouble());
        }
        const double ratio = std::clamp(st.value(QStringLiteral("cl")).toDouble() / std::max(0.05, st.value(QStringLiteral("cl_max")).toDouble()), 0.0, 1.0);
        // calm emerald when lightly loaded, amber, then coral at the stall
        const QColor col = ratio < 0.6 ? kSuccess : ratio < 0.85 ? kWarn : kSignal;
        p.setPen(QPen(alpha(col, 70), 0.5));
        p.setBrush(alpha(col, int(70 + 150 * ratio)));
        p.drawPolygon(poly);
    }
    // outlines
    for (const Quad &q : quads) {
        QPolygonF poly;
        poly << mapQ(q.le0) << mapQ(q.le1) << mapQ(q.te1) << mapQ(q.te0);
        if (q.vertical) {
            p.setPen(QPen(kBone, 2.4));
            p.drawLine(mapQ(q.le0), mapQ(q.te0));
            p.setPen(QPen(alpha(kBone, 120), 1, Qt::DashLine));
            p.drawLine(mapQ(q.le1), mapQ(q.te1));
            continue;
        }
        p.setPen(QPen(kBone, 1.4));
        p.setBrush(panels.isEmpty() ? QBrush(alpha(kBone, 18)) : QBrush(Qt::NoBrush));  // explicit: Qt::NoBrush would convert to QColor(black)
        p.drawPolygon(poly);
    }
    p.setPen(QPen(alpha(kBone, 60), 1, Qt::DashDotLine));  // centreline
    p.drawLine(map(0, xmin - 0.04), map(0, xmax + 0.04));

    // centre of gravity and neutral point
    p.setFont(ui(9, 500));
    const QPointF cg = map(0, cgX_);
    p.setPen(QPen(kBone, 1.4));
    p.setBrush(kVoid);
    p.drawEllipse(cg, 7, 7);
    p.setBrush(kBone);
    p.setPen(Qt::NoPen);
    p.drawPie(QRectF(cg - QPointF(7, 7), QSizeF(14, 14)), 0, 90 * 16);
    p.drawPie(QRectF(cg - QPointF(7, 7), QSizeF(14, 14)), 180 * 16, 90 * 16);
    p.setPen(kBone);
    p.drawText(cg + QPointF(12, 4), tr("CG"));
    const QJsonObject stab = report_.value(QStringLiteral("stability")).toObject();
    if (stab.contains(QStringLiteral("x_np"))) {
        const QPointF np = map(0, stab.value(QStringLiteral("x_np")).toDouble());
        p.setPen(QPen(kAcid, 1.6));
        p.setBrush(Qt::NoBrush);
        QPolygonF tri;
        tri << np + QPointF(0, -7) << np + QPointF(7, 6) << np + QPointF(-7, 6);
        p.drawPolygon(tri);
        p.drawText(np + QPointF(-34, 4), tr("NP"));
    }
    // scale bar (0.2 / 0.5 m)
    const double barM = (2 * ymax > 1.2) ? 0.5 : 0.2;
    const QPointF b0(width() - margin - barM * sc, height() - 16);
    p.setPen(QPen(kDim, 1.2));
    p.drawLine(b0, b0 + QPointF(barM * sc, 0));
    p.setFont(ui(8.5));
    p.drawText(QRectF(b0.x(), b0.y() - 16, barM * sc, 14), Qt::AlignCenter, QStringLiteral("%1 m").arg(barM));
    p.drawText(QRectF(14, height() - 24, 200, 16), Qt::AlignLeft, tr("Nose up · Top view"));
    p.restore();
}

// ---------------------------------------------------------------- timeline
TimelineView::TimelineView(QWidget *parent) : QWidget(parent) {
    setAttribute(Qt::WA_TranslucentBackground);
}

void TimelineView::setEntries(const QList<Entry> &entries, const QString &emptyText) {
    entries_ = entries;
    empty_ = emptyText;
    updateGeometry();
    update();
}

int TimelineView::entryHeight(const Entry &e) const {
    const QFontMetrics fm(ui(10));
    int h = 30;
    const int textW = std::max(120, width() - 190);
    for (const QString &l : e.lines) h += fm.boundingRect(QRect(0, 0, textW, 1000), Qt::TextWordWrap, l).height() + 2;
    return h + 14;
}

QSize TimelineView::sizeHint() const {
    int h = 24;
    for (const Entry &e : entries_) h += entryHeight(e);
    return {400, std::max(h, 80)};
}

void TimelineView::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    if (entries_.isEmpty()) {
        p.setPen(kDim);
        p.setFont(ui(10));
        p.drawText(rect(), Qt::AlignCenter, empty_);
        return;
    }
    const double rail = 132;
    p.setPen(QPen(QColor(255, 255, 255, 26), 1.5));
    p.drawLine(QPointF(rail, 12), QPointF(rail, height() - 12));
    double y = 16;
    const int textW = std::max(120, width() - 190);
    for (const Entry &e : entries_) {
        const int h = entryHeight(e);
        p.setFont(ui(9.5));
        p.setPen(kDim);
        p.drawText(QRectF(8, y, rail - 22, 18), Qt::AlignRight | Qt::AlignVCenter, e.date);
        p.setPen(QPen(kVoid, 2));
        p.setBrush(e.color);
        p.drawEllipse(QPointF(rail, y + 9), 5.5, 5.5);
        p.setFont(ui(10.5, 500));
        p.setPen(e.color);
        const QString head = e.kind.toUpper() + (e.title.isEmpty() ? QString() : QStringLiteral("   ") + e.title);
        p.drawText(QRectF(rail + 18, y, width() - rail - 30, 20), Qt::AlignLeft | Qt::AlignVCenter, head);
        p.setFont(ui(10));
        p.setPen(kBone);
        double ly = y + 24;
        for (const QString &l : e.lines) {
            const QRect r = QFontMetrics(p.font()).boundingRect(QRect(0, 0, textW, 1000), Qt::TextWordWrap, l);
            p.drawText(QRectF(rail + 18, ly, textW, r.height()), Qt::TextWordWrap, l);
            ly += r.height() + 2;
        }
        y += h;
    }
}
