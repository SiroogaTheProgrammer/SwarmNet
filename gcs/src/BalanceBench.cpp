#include "BalanceBench.h"

#include "Plate.h"
#include "Py.h"
#include "Theme.h"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSplitter>
#include <QTextBrowser>
#include <QTimer>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

using namespace theme;

// ------------------------------------------------------------------------------ state
double BalanceState::mass() const {
    double m = 0;
    for (const auto &i : items) m += i.kg;
    return m;
}

double BalanceState::cg() const {
    double m = 0, mx = 0;
    for (const auto &i : items) {
        m += i.kg;
        mx += i.kg * i.x;
    }
    return m > 0 ? mx / m : 0;
}

QString BalanceState::status() const {
    const double c = cg();
    if (margin() < 0) return QObject::tr("unstable");
    if (c < lo) return QObject::tr("nose-heavy");
    if (c > hi) return QObject::tr("tail-heavy");
    return QObject::tr("in range");
}

// "3S 4200 mAh LiPo (about 140 x 45 x 25 mm; weigh it)" -> "3S 4200 mAh LiPo"
static QString shortName(QString n) {
    const int paren = n.indexOf(QLatin1String(" ("));
    if (paren > 0) n = n.left(paren);
    if (n.size() > 30) n = n.left(28) + QStringLiteral("…");
    return n;
}

// ------------------------------------------------------------------------------ side view
// x aft runs left to right (nose on the left), z up. Movable items drag along x.
class BalanceView : public QWidget {
public:
    BalanceView(BalanceState *s, std::function<void()> changed) : state_(s), changed_(std::move(changed)) {
        setMouseTracking(true);
        setMinimumSize(520, 360);
        tick_ = new QTimer(this);
        tick_->setInterval(16);
        connect(tick_, &QTimer::timeout, this, [this] {
            const double goal = goalTilt();
            tilt_ += (goal - tilt_) * 0.18;
            if (std::abs(goal - tilt_) < 0.01) {
                tilt_ = goal;
                tick_->stop();
            }
            QWidget::update();
        });
    }

    void setSilhouette(const QJsonObject &mesh) {
        tris_.clear();
        lo_ = QPointF(1e9, 1e9);
        hi_ = QPointF(-1e9, -1e9);
        for (const QJsonValue &pv : mesh.value(QStringLiteral("parts")).toArray()) {
            const QJsonObject p = pv.toObject();
            const QString g = p.value(QStringLiteral("group")).toString();
            const QString k = p.value(QStringLiteral("kind")).toString();
            if (g == QStringLiteral("internal") || g == QStringLiteral("structure")) continue;
            if (k == QStringLiteral("prop") || k == QStringLiteral("rotor")) continue;
            const QJsonArray v = p.value(QStringLiteral("vertices")).toArray();
            const QJsonArray ix = p.value(QStringLiteral("indices")).toArray();
            for (int t = 0; t + 2 < ix.size(); t += 3) {
                QPolygonF tri;
                for (int c = 0; c < 3; ++c) {
                    const int i = ix[t + c].toInt();
                    const QPointF q(v[3 * i].toDouble(), v[3 * i + 2].toDouble());
                    tri << q;
                    lo_.setX(std::min(lo_.x(), q.x()));
                    lo_.setY(std::min(lo_.y(), q.y()));
                    hi_.setX(std::max(hi_.x(), q.x()));
                    hi_.setY(std::max(hi_.y(), q.y()));
                }
                tris_ << tri;
            }
        }
        cache_ = QPixmap();
        QWidget::update();
    }
    void refresh() {
        if (!tick_->isActive()) tick_->start();
        QWidget::update();
    }

protected:
    void resizeEvent(QResizeEvent *) override { cache_ = QPixmap(); }

    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
        p.setPen(QPen(QColor(255, 255, 255, 26), 1));
        p.setBrush(kViewportBg);
        p.drawRoundedRect(r, kRadiusPanel, kRadiusPanel);
        if (tris_.isEmpty() && state_->items.isEmpty()) {
            p.setPen(kDim);
            p.setFont(ui(11));
            p.drawText(rect(), Qt::AlignCenter, tr("Pick a model, or upload one, to balance it"));
            return;
        }
        fitTransform();
        drawSilhouette(p);
        const QRectF plot = plotRect();
        const auto X = [&](double x) { return plot.left() + (x - x0_) * scale_; };
        const auto Z = [&](double z) { return midY_ - z * scale_; };

        const double cg = state_->cg();
        if (!state_->aero) {
            drawMeshCg(p, X(cg), Z(state_->cgZ));
            drawScale(p, plot, X);
            return;
        }
        // safe CG band and the target line, full height of the side view
        const QRectF band(QPointF(X(state_->lo), plot.top()), QPointF(X(state_->hi), plot.bottom()));
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(0x34, 0xC7, 0x84, 26));
        p.drawRect(band);
        p.setPen(QPen(QColor(0x34, 0xC7, 0x84, 120), 1, Qt::DashLine));
        p.drawLine(QPointF(band.left(), plot.top()), QPointF(band.left(), plot.bottom()));
        p.drawLine(QPointF(band.right(), plot.top()), QPointF(band.right(), plot.bottom()));
        p.setFont(ui(8.5, 500));
        p.setPen(QColor(0x34, 0xC7, 0x84));
        p.drawText(QRectF(band.left() - 60, plot.top() + 2, band.width() + 120, 14), Qt::AlignCenter, tr("safe CG"));
        p.setPen(QPen(QColor(255, 255, 255, 90), 1, Qt::DotLine));
        p.drawLine(QPointF(X(state_->targetX()), plot.top() + 18), QPointF(X(state_->targetX()), plot.bottom()));

        // mass items: airframe masses as small fixed dots; removable ones as draggable chips
        for (int i = 0; i < state_->items.size(); ++i) {
            const BalanceItem &it = state_->items[i];
            const QPointF c(X(it.x), Z(it.hasZ ? it.z : 0));
            const double rad = std::clamp(3.0 + 9.0 * std::sqrt(it.kg), 3.0, 15.0);
            QColor col = it.battery ? kWarn : (it.ballast ? kSignal : (it.movable ? QColor(0xE6, 0xEA, 0xEF) : QColor(0x7A, 0x82, 0x8C)));
            if (i == hover_ || i == drag_) col = col.lighter(125);
            p.setPen(QPen(QColor(0, 0, 0, 160), 1.2));
            p.setBrush(col);
            p.drawEllipse(c, it.movable ? rad : std::min(rad, 5.0), it.movable ? rad : std::min(rad, 5.0));
            if (it.movable) {
                p.setPen(QPen(QColor(255, 255, 255, 50), 1, Qt::DotLine));
                if (std::abs(it.x - it.x0) > 1e-4) p.drawLine(QPointF(X(it.x0), c.y()), c);  // where it was
                if (i == hover_ || i == drag_ || it.battery || it.ballast) {
                    QString t = shortName(it.name);
                    t += QStringLiteral("  %1 g · %2 mm").arg(it.kg * 1000, 0, 'f', 0).arg(it.x * 1000, 0, 'f', 0);
                    chip(p, c + QPointF(-rad, rad + 22), t, col);  // below the CG disc and NP triangle, which sit on the line
                }
            }
        }
        // neutral point and CG
        const double ny = Z(0);
        QPainterPath tri;
        tri.moveTo(X(state_->xNp), ny - 9);
        tri.lineTo(X(state_->xNp) + 8, ny + 6);
        tri.lineTo(X(state_->xNp) - 8, ny + 6);
        tri.closeSubpath();
        p.setPen(QPen(QColor(0, 0, 0, 180), 1.5));
        p.setBrush(kCyan);
        p.drawPath(tri);
        chip(p, QPointF(X(state_->xNp) + 6, ny - 48), QStringLiteral("NP"), kCyan);  // above the CG chip: they are often close
        const QPointF g(X(cg), ny);
        p.setPen(QPen(QColor(0, 0, 0, 200), 1.5));
        p.setBrush(kBone);
        p.drawEllipse(g, 9, 9);
        p.setBrush(QColor(0x10, 0x11, 0x15));
        p.setPen(Qt::NoPen);
        p.drawPie(QRectF(g.x() - 9, g.y() - 9, 18, 18), 0, 90 * 16);
        p.drawPie(QRectF(g.x() - 9, g.y() - 9, 18, 18), 180 * 16, 90 * 16);
        chip(p, g + QPointF(10, -26), QStringLiteral("CG"), kBone);

        drawBeam(p);
        drawScale(p, plot, X);
    }

    // datum scale along the bottom of the side view, every 100 mm
    template <typename F> void drawScale(QPainter &p, const QRectF &plot, F X) {
        p.setFont(ui(8));
        p.setPen(kDim);
        const double step = 0.1;
        for (double x = std::ceil(x0_ / step) * step; X(x) < plot.right(); x += step) {
            p.drawLine(QPointF(X(x), plot.bottom()), QPointF(X(x), plot.bottom() + 4));
            p.drawText(QRectF(X(x) - 30, plot.bottom() + 5, 60, 12), Qt::AlignCenter, QString::number(std::lround(x * 1000)));
        }
    }

    // an uploaded mesh: the CG where it really is (x and z), with plumb and level lines
    void drawMeshCg(QPainter &p, double gx, double gz) {
        const QRectF plot = plotRect();
        p.setPen(QPen(QColor(255, 255, 255, 70), 1, Qt::DashLine));
        p.drawLine(QPointF(gx, plot.top()), QPointF(gx, plot.bottom()));
        p.drawLine(QPointF(plot.left(), gz), QPointF(plot.right(), gz));
        const QPointF g(gx, gz);
        p.setPen(QPen(QColor(0, 0, 0, 200), 1.5));
        p.setBrush(kBone);
        p.drawEllipse(g, 9, 9);
        p.setBrush(QColor(0x10, 0x11, 0x15));
        p.setPen(Qt::NoPen);
        p.drawPie(QRectF(g.x() - 9, g.y() - 9, 18, 18), 0, 90 * 16);
        p.drawPie(QRectF(g.x() - 9, g.y() - 9, 18, 18), 180 * 16, 90 * 16);
        chip(p, g + QPointF(10, -26), QStringLiteral("CG"), kBone);
    }

    void mousePressEvent(QMouseEvent *e) override {
        drag_ = pick(e->position());
        if (drag_ >= 0) setCursor(Qt::ClosedHandCursor);
    }
    void mouseMoveEvent(QMouseEvent *e) override {
        if (drag_ >= 0) {
            const QRectF plot = plotRect();
            double x = x0_ + (e->position().x() - plot.left()) / scale_;
            x = std::clamp(x, lo_.x(), hi_.x());
            state_->items[drag_].x = std::round(x * 1000) / 1000;  // 1 mm steps
            changed_();
            refresh();
            return;
        }
        const int h = pick(e->position());
        if (h != hover_) {
            hover_ = h;
            setCursor(h >= 0 ? Qt::OpenHandCursor : Qt::ArrowCursor);
            QWidget::update();
        }
    }
    void mouseReleaseEvent(QMouseEvent *) override {
        drag_ = -1;
        setCursor(hover_ >= 0 ? Qt::OpenHandCursor : Qt::ArrowCursor);
        QWidget::update();
    }

private:
    QRectF plotRect() const { return QRectF(rect()).adjusted(24, 30, -24, -120); }

    void fitTransform() {
        const QRectF plot = plotRect();
        double a = lo_.x(), b = hi_.x(), zl = lo_.y(), zh = hi_.y();
        for (const auto &i : state_->items) {
            a = std::min(a, i.x);
            b = std::max(b, i.x);
        }
        if (tris_.isEmpty()) zl = -0.05, zh = 0.05;
        a -= 0.04, b += 0.04;
        scale_ = std::min(plot.width() / std::max(1e-3, b - a), plot.height() / std::max(1e-3, (zh - zl) * 1.4));
        x0_ = a - (plot.width() / scale_ - (b - a)) / 2;
        midY_ = plot.center().y() + (zh + zl) / 2 * scale_;
    }

    void drawSilhouette(QPainter &p) {
        if (tris_.isEmpty()) return;
        if (cache_.size() != size() * devicePixelRatioF()) {
            cache_ = QPixmap(size() * devicePixelRatioF());
            cache_.setDevicePixelRatio(devicePixelRatioF());
            cache_.fill(Qt::transparent);
            QPainter c(&cache_);
            c.setRenderHint(QPainter::Antialiasing, false);  // seams between triangles would show with AA
            c.setPen(Qt::NoPen);
            c.setBrush(QColor(0x5A, 0x60, 0x68));
            const QRectF plot = plotRect();
            for (const QPolygonF &t : tris_) {
                QPolygonF s;
                for (const QPointF &q : t) s << QPointF(plot.left() + (q.x() - x0_) * scale_, midY_ - q.y() * scale_);
                c.drawPolygon(s);
            }
        }
        p.save();
        p.setOpacity(0.55);
        p.drawPixmap(0, 0, cache_);
        p.restore();
    }

    // The fingertip test: a beam on a fulcrum at the target CG; it tips toward the heavy end.
    double goalTilt() const {
        if (state_->items.isEmpty()) return 0;
        return std::clamp((state_->cg() - state_->targetX()) / state_->mac * 60.0, -9.0, 9.0);
    }
    void drawBeam(QPainter &p) {
        const QRectF strip = QRectF(rect()).adjusted(24, height() - 96, -24, -14);
        const QPointF f(strip.center().x(), strip.top() + 46);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(255, 255, 255, 40));
        QPainterPath ful;
        ful.moveTo(f);
        ful.lineTo(f + QPointF(14, 26));
        ful.lineTo(f + QPointF(-14, 26));
        ful.closeSubpath();
        p.drawPath(ful);
        p.save();
        p.translate(f);
        p.rotate(tilt_);
        const double half = std::min(strip.width() * 0.32, 260.0);
        p.setBrush(QColor(0xC9, 0xCF, 0xD4));
        p.drawRoundedRect(QRectF(-half, -5, 2 * half, 6), 3, 3);
        p.setFont(ui(8.5, 500));
        p.setPen(kDim);
        p.drawText(QRectF(-half, -22, 80, 14), Qt::AlignLeft | Qt::AlignVCenter, tr("nose"));
        p.drawText(QRectF(half - 80, -22, 80, 14), Qt::AlignRight | Qt::AlignVCenter, tr("tail"));
        p.restore();
        const double d = (state_->cg() - state_->targetX()) * 1000;
        QString t = std::abs(d) < 1.5 ? tr("balanced on the target") : (d < 0 ? tr("nose-heavy by %1 mm") : tr("tail-heavy by %1 mm")).arg(std::abs(d), 0, 'f', 0);
        p.setFont(ui(10, 500));
        p.setPen(std::abs(d) < 1.5 ? QColor(0x34, 0xC7, 0x84) : kBone);
        p.drawText(QRectF(strip.left(), strip.bottom() - 18, strip.width(), 18), Qt::AlignCenter,
                   tr("Fingertip test at the target CG: %1").arg(t));
    }

    int pick(const QPointF &at) const {
        const QRectF plot = plotRect();
        int best = -1;
        double bd = 18;
        for (int i = 0; i < state_->items.size(); ++i) {
            const auto &it = state_->items[i];
            if (!it.movable) continue;
            const QPointF c(plot.left() + (it.x - x0_) * scale_, midY_ - (it.hasZ ? it.z : 0) * scale_);
            const double d = std::hypot(c.x() - at.x(), c.y() - at.y());
            if (d < bd) bd = d, best = i;
        }
        return best;
    }

    static void chip(QPainter &p, const QPointF &at, const QString &text, const QColor &ink) {
        p.setFont(ui(8.5, 600));
        const QRectF box(at, QSizeF(p.fontMetrics().horizontalAdvance(text) + 12, 17));
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(0x0D, 0x0E, 0x11, 215));
        p.drawRoundedRect(box, 8.5, 8.5);
        p.setPen(ink);
        p.drawText(box, Qt::AlignCenter, text);
    }

    BalanceState *state_;
    std::function<void()> changed_;
    QVector<QPolygonF> tris_;
    QPointF lo_, hi_;
    QPixmap cache_;
    double scale_ = 1, x0_ = 0, midY_ = 0, tilt_ = 0;
    int drag_ = -1, hover_ = -1;
    QTimer *tick_;
};

// ------------------------------------------------------------------------------ bench
namespace {
QTextBrowser *infoBox() {
    auto *t = new QTextBrowser;
    t->setOpenLinks(false);
    t->setFont(ui(10.5));
    t->document()->setDefaultStyleSheet(QStringLiteral(
        "table { border-collapse: collapse; } td { padding: 3px 12px 3px 0; } .dim { color: %1; } "
        ".ok { color: #34C784; } .bad { color: %2; } .warn { color: %3; }")
        .arg(kDim.name(), kSignal.name(), kWarn.name()));
    return t;
}
QString mm(double m) { return QString::number(m * 1000, 'f', 0) + QStringLiteral(" mm"); }
}  // namespace

BalanceBench::BalanceBench(QWidget *parent) : QWidget(parent) {
    auto *row = new QHBoxLayout(this);
    row->setContentsMargins(0, 0, 0, 0);
    auto *split = new QSplitter(Qt::Horizontal);
    split->setChildrenCollapsible(false);
    row->addWidget(split);

    // left: the side view with the pick bar above it
    auto *left = new QWidget;
    auto *col = new QVBoxLayout(left);
    col->setContentsMargins(0, 0, 0, 0);
    col->setSpacing(10);
    auto *bar = new QHBoxLayout;
    title_ = new QLabel(tr("Balance"));
    title_->setFont(ui(15, 600));
    model_ = new QComboBox;
    model_->setMinimumContentsLength(8);
    model_->setToolTip(tr("A fleet model"));
    upload_ = new QPushButton(tr("Upload model…"));
    upload_->setToolTip(tr("Balance any model revision file (.toml), not only the fleet's"));
    reset_ = new QPushButton(tr("Reset positions"));
    bar->addWidget(title_);
    bar->addStretch();
    bar->addWidget(model_);
    bar->addWidget(upload_);
    bar->addWidget(reset_);
    col->addLayout(bar);
    view_ = new BalanceView(&state_, [this] { update(); });
    col->addWidget(view_, 1);
    movesHint_ = new QLabel;
    movesHint_->setObjectName(QStringLiteral("dim"));
    movesHint_->setWordWrap(true);
    movesHint_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    col->addWidget(movesHint_);
    split->addWidget(left);

    // right: the numbers, the fixes, and what leaving things out does
    auto *right = new QSplitter(Qt::Vertical);
    auto *numPlate = new Plate(tr("Balance sheet"));
    status_ = new QLabel;
    status_->setFont(ui(12, 600));
    numPlate->body()->addWidget(status_);
    numbers_ = infoBox();
    numPlate->body()->addWidget(numbers_, 1);
    auto *tRow = new QHBoxLayout;
    auto *tl = new QLabel(tr("Target static margin"));
    target_ = new QDoubleSpinBox;
    target_->setRange(2, 30);
    target_->setDecimals(1);
    target_->setSingleStep(0.5);
    target_->setSuffix(QStringLiteral(" %"));
    target_->setValue(10);
    tRow->addWidget(tl, 1);
    tRow->addWidget(target_);
    numPlate->body()->addLayout(tRow);
    applyMove_ = new QPushButton;
    applyMove_->setProperty("kind", "primary");
    applyBallast_ = new QPushButton;
    numPlate->body()->addWidget(applyMove_);
    numPlate->body()->addWidget(applyBallast_);
    right->addWidget(numPlate);
    auto *dropPlate = new Plate(tr("Without each item"));
    drops_ = infoBox();
    dropPlate->body()->addWidget(drops_);
    right->addWidget(dropPlate);
    right->setStretchFactor(0, 3);
    right->setStretchFactor(1, 2);
    right->setMinimumWidth(320);
    split->addWidget(right);
    split->setStretchFactor(0, 1);
    split->setStretchFactor(1, 0);
    split->setSizes({1000, 380});

    connect(model_, &QComboBox::currentTextChanged, this, [this](const QString &c) {
        if (!loading_ && !c.isEmpty()) open(c);
    });
    connect(upload_, &QPushButton::clicked, this, &BalanceBench::uploadFile);
    connect(reset_, &QPushButton::clicked, this, [this] {
        state_.items.erase(std::remove_if(state_.items.begin(), state_.items.end(), [](const BalanceItem &i) { return i.ballast; }),
                           state_.items.end());
        for (auto &i : state_.items) i.x = i.x0;
        update();
        view_->refresh();
    });
    connect(target_, &QDoubleSpinBox::valueChanged, this, [this](double v) {
        state_.target = v / 100;
        update();
        view_->refresh();
    });
    // the exact fixes: x_i' = x_i + M (x_t − x_cg) / m_i, and ballast b = M (x_t − x_cg) / (x_b − x_t)
    connect(applyMove_, &QPushButton::clicked, this, [this] {
        for (auto &i : state_.items)
            if (i.battery) i.x += state_.mass() * (state_.targetX() - state_.cg()) / i.kg;
        update();
        view_->refresh();
    });
    connect(applyBallast_, &QPushButton::clicked, this, [this] {
        const double t = state_.targetX(), c = state_.cg(), m = state_.mass();
        const double xb = t < c ? state_.noseX : state_.tailX;
        const double b = m * (t - c) / (xb - t);
        if (b <= 0) return;
        BalanceItem it;
        it.name = tr("ballast");
        it.kg = b;
        it.x = it.x0 = xb;
        it.movable = it.ballast = true;
        state_.items << it;
        update();
        view_->refresh();
    });
    update();
}

void BalanceBench::setModels(const QStringList &codes) {
    loading_ = true;
    const QString keep = code_;
    model_->clear();
    model_->addItems(codes);
    if (!keep.isEmpty()) model_->setCurrentText(keep);
    else model_->setCurrentIndex(-1);
    loading_ = false;
}

void BalanceBench::open(const QString &code) {
    code_ = code;
    loading_ = true;
    model_->setCurrentText(code);
    loading_ = false;
    load({code}, QByteArray(), code);
}

void BalanceBench::openText(const QString &toml, const QString &label) {
    code_.clear();
    load({QStringLiteral("--stdin")}, toml.toUtf8(), label);
}

void BalanceBench::uploadFile() {
    const QString path = QFileDialog::getOpenFileName(this, tr("Upload a model to balance"), QString(),
                                                      tr("Models and meshes (*.toml *.stl *.obj);;Model revision (*.toml);;3D mesh (*.stl *.obj)"));
    if (path.isEmpty()) return;
    if (!path.endsWith(QStringLiteral(".toml"), Qt::CaseInsensitive)) {
        loadMesh(path);
        return;
    }
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return;
    openText(QString::fromUtf8(f.readAll()), QFileInfo(path).fileName());
}

void BalanceBench::loadMesh(const QString &path) {
    const int id = ++request_;
    code_.clear();
    title_->setText(tr("Balance · %1").arg(QFileInfo(path).fileName()));
    status_->setText(tr("Reading the mesh…"));
    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("balance"), QStringLiteral("--mesh"), path},
             [this, id](const QJsonDocument &doc, const QString &err) {
                 if (id != request_) return;
                 if (!err.isEmpty()) {
                     status_->setText(tr("Could not read the mesh: %1").arg(err.left(300)));
                     return;
                 }
                 const QJsonObject b = doc.object();
                 state_ = BalanceState{};
                 state_.aero = false;
                 state_.meshInfo = b;
                 const QJsonArray cg = b.value(QStringLiteral("cg_m")).toArray();
                 state_.cgY = cg.at(1).toDouble();
                 state_.cgZ = cg.at(2).toDouble();
                 for (const QJsonValue &v : b.value(QStringLiteral("items")).toArray()) {
                     const QJsonObject o = v.toObject();
                     BalanceItem it;
                     it.name = o.value(QStringLiteral("name")).toString();
                     it.kg = o.value(QStringLiteral("kg")).toDouble();
                     it.x = it.x0 = o.value(QStringLiteral("x")).toDouble();
                     it.z = o.value(QStringLiteral("z_m")).toDouble();
                     it.hasZ = true;
                     state_.items << it;
                 }
                 mesh_ = QJsonObject();
                 view_->setSilhouette(b);
                 update();
                 view_->refresh();
             });
}

void BalanceBench::load(const QStringList &args, const QByteArray &stdinText, const QString &label) {
    const int id = ++request_;
    title_->setText(tr("Balance · %1").arg(label));
    status_->setText(tr("Analysing…"));
    const QString mod = QStringLiteral("swarmnet.design");
    py::jsonInput(this, mod, QStringList{QStringLiteral("balance")} + args, stdinText,
                  [this, id](const QJsonDocument &doc, const QString &err) {
                      if (id != request_) return;
                      if (!err.isEmpty()) {
                          status_->setText(tr("Could not balance it: %1").arg(err.left(300)));
                          return;
                      }
                      setBalance(doc.object());
                  });
    py::jsonInput(this, mod, QStringList{QStringLiteral("mesh")} + args, stdinText,
                  [this, id](const QJsonDocument &doc, const QString &err) {
                      if (id != request_ || !err.isEmpty()) return;
                      setMesh(doc.object());
                  });
}

void BalanceBench::setBalance(const QJsonObject &b) {
    state_ = BalanceState{};
    state_.xNp = b.value(QStringLiteral("x_np")).toDouble();
    state_.mac = b.value(QStringLiteral("mac")).toDouble(0.1);
    state_.macX = b.value(QStringLiteral("mac_x")).toDouble();
    const QJsonArray range = b.value(QStringLiteral("cg_range")).toArray();
    state_.lo = range.at(0).toDouble();
    state_.hi = range.at(1).toDouble();
    state_.target = target_->value() / 100;
    state_.rootLe = b.value(QStringLiteral("cg_x")).toDouble() -
                    b.value(QStringLiteral("balance_point")).toObject().value(QStringLiteral("behind_root_le_mm")).toDouble() / 1000;
    QSet<QString> removable;
    for (const QJsonValue &d : b.value(QStringLiteral("drops")).toArray())
        removable.insert(d.toObject().value(QStringLiteral("without")).toString());
    const QString bat = b.value(QStringLiteral("battery")).toString();
    for (const QJsonValue &v : b.value(QStringLiteral("items")).toArray()) {
        const QJsonObject o = v.toObject();
        BalanceItem it;
        it.name = o.value(QStringLiteral("name")).toString();
        it.kg = o.value(QStringLiteral("kg")).toDouble();
        it.x = it.x0 = o.value(QStringLiteral("x")).toDouble();
        it.battery = it.name == bat;
        it.movable = it.battery || removable.contains(it.name);
        state_.items << it;
    }
    // nose and tail ballast stations, as the engine places them
    for (const QJsonValue &f : b.value(QStringLiteral("fixes")).toArray()) {
        const QJsonObject o = f.toObject();
        if (o.value(QStringLiteral("kind")).toString() != QStringLiteral("ballast")) continue;
        (o.value(QStringLiteral("x")).toDouble() < state_.cg() ? state_.noseX : state_.tailX) = o.value(QStringLiteral("x")).toDouble();
    }
    if (!mesh_.isEmpty()) setMesh(mesh_);
    update();
    view_->refresh();
}

void BalanceBench::setMesh(const QJsonObject &m) {
    mesh_ = m;
    const QJsonObject bounds = m.value(QStringLiteral("bounds")).toObject();
    const double minX = bounds.value(QStringLiteral("min")).toArray().at(0).toDouble();
    const double maxX = bounds.value(QStringLiteral("max")).toArray().at(0).toDouble();
    if (state_.noseX == 0) state_.noseX = minX + 0.02;
    if (state_.tailX == 0) state_.tailX = maxX - 0.02;
    // place each item at its internal box's height when the mesh has one with its name
    QHash<QString, double> z;
    for (const QJsonValue &pv : m.value(QStringLiteral("parts")).toArray()) {
        const QJsonObject p = pv.toObject();
        if (p.value(QStringLiteral("group")).toString() != QStringLiteral("internal")) continue;
        z.insert(p.value(QStringLiteral("name")).toString(), p.value(QStringLiteral("centroid")).toArray().at(2).toDouble());
    }
    for (auto &it : state_.items)
        if (z.contains(it.name)) it.z = z.value(it.name), it.hasZ = true;
    view_->setSilhouette(m);
}

void BalanceBench::update() {
    if (state_.items.isEmpty()) {
        status_->setText(tr("Pick a fleet model or upload a .toml"));
        numbers_->clear();
        drops_->setHtml(tr("<p class='dim'>Load a model revision to see what each item does to the balance. "
                           "For a mesh, the airframe is one item: its printed shell plus infill.</p>"));
        target_->setEnabled(false);
        applyMove_->setVisible(false);
        applyBallast_->setVisible(false);
        movesHint_->clear();
        return;
    }
    if (!state_.aero) {
        const QJsonObject b = state_.meshInfo, af = b.value(QStringLiteral("airframe")).toObject(), me = b.value(QStringLiteral("mesh")).toObject();
        const QJsonObject in = b.value(QStringLiteral("inertia_kgm2")).toObject();
        status_->setText(tr("Uploaded mesh · %1").arg(me.value(QStringLiteral("closed")).toBool() ? tr("closed solid") : tr("open surface: volume is approximate")));
        QString h = QStringLiteral("<table>");
        auto rowm = [&](const QString &k, const QString &v) { h += QStringLiteral("<tr><td class='dim'>%1</td><td>%2</td></tr>").arg(k, v); };
        rowm(tr("Mass"), QStringLiteral("%1 kg").arg(state_.mass(), 0, 'f', 3));
        rowm(tr("Airframe"), tr("%1 g, %2 %3").arg(af.value(QStringLiteral("mass_kg")).toDouble() * 1000, 0, 'f', 0)
                                 .arg(af.value(QStringLiteral("material")).toString(), af.value(QStringLiteral("mode")).toString()));
        rowm(tr("CG x (aft of datum)"), mm(state_.cg()));
        rowm(tr("CG y (right of centre)"), mm(std::abs(state_.cgY) < 5e-4 ? 0.0 : state_.cgY));
        rowm(tr("CG z (above datum)"), mm(state_.cgZ));
        QStringList dims;
        for (const QJsonValue &v : me.value(QStringLiteral("overall_mm")).toArray()) dims << QString::number(std::lround(v.toDouble()));
        rowm(tr("Size (L × W × H)"), tr("%1 mm").arg(dims.join(QStringLiteral(" × "))));
        rowm(tr("Inertia Ixx · Iyy · Izz"), QStringLiteral("%1 · %2 · %3 kg·m²").arg(in.value(QStringLiteral("ixx")).toDouble(), 0, 'f', 4)
                                                   .arg(in.value(QStringLiteral("iyy")).toDouble(), 0, 'f', 4).arg(in.value(QStringLiteral("izz")).toDouble(), 0, 'f', 4));
        h += QStringLiteral("</table>");
        for (const QJsonValue &w : b.value(QStringLiteral("warnings")).toArray()) h += QStringLiteral("<p class='warn'>%1</p>").arg(w.toString().toHtmlEscaped());
        h += QStringLiteral("<p class='dim'>A mesh carries no aerodynamics, so there is no neutral point or safe range here: balance a model revision (.toml) for those.</p>");
        numbers_->setHtml(h);
        drops_->setHtml(tr("<p class='dim'>Load a model revision to see what each item does to the balance. "
                           "For a mesh, the airframe is one item: its printed shell plus infill.</p>"));
        target_->setEnabled(false);
        applyMove_->setVisible(false);
        applyBallast_->setVisible(false);
        movesHint_->setText(tr("Printed-shell estimate; add the battery and parts with --point on the command line: python -m swarmnet.design balance --mesh FILE --point \"battery=0.32@0.125\""));
        return;
    }
    target_->setEnabled(true);
    const double cg = state_.cg(), m = state_.mass(), sm = state_.margin();
    const QString st = state_.status();
    const bool ok = st == tr("in range");
    status_->setText(QStringLiteral("<span style='color:%1'>●</span>  %2 · static margin %3 %")
                         .arg(ok ? QStringLiteral("#34C784") : (sm < 0 ? kSignal.name() : kWarn.name()), st[0].toUpper() + st.mid(1))
                         .arg(sm * 100, 0, 'f', 1));
    QString h = QStringLiteral("<table>");
    auto rowf = [&](const QString &k, const QString &v, const QString &cls = QString()) {
        h += QStringLiteral("<tr><td class='dim'>%1</td><td class='%3'>%2</td></tr>").arg(k, v, cls);
    };
    rowf(tr("Mass"), QStringLiteral("%1 kg").arg(m, 0, 'f', 3));
    rowf(tr("Centre of gravity"), QStringLiteral("%1 · %2 % MAC").arg(mm(cg)).arg((cg - state_.macX) / state_.mac * 100, 0, 'f', 1));
    rowf(tr("Neutral point"), mm(state_.xNp));
    rowf(tr("Safe CG range"), QStringLiteral("%1 – %2").arg(mm(state_.lo), mm(state_.hi)));
    rowf(tr("Target CG"), QStringLiteral("%1 (%2 % margin)").arg(mm(state_.targetX())).arg(state_.target * 100, 0, 'f', 1));
    rowf(tr("Fingertip point"), tr("%1 behind the root leading edge").arg(mm(cg - state_.rootLe)));
    double bkg = 0;
    for (const auto &i : state_.items)
        if (i.battery) bkg = i.kg;
    if (bkg > 0) rowf(tr("Battery lever"), tr("10 mm of battery moves the CG %1 mm").arg(bkg / m * 10, 0, 'f', 1));
    h += QStringLiteral("</table>");
    numbers_->setHtml(h);

    // exact fixes for the current positions
    const double t = state_.targetX();
    const double need = t - cg;
    const bool done = std::abs(need) < 0.0005;
    applyMove_->setVisible(bkg > 0 && !done);
    if (bkg > 0) {
        const double dx = m * need / bkg;
        applyMove_->setText(tr("Move battery %1 mm %2").arg(std::abs(dx) * 1000, 0, 'f', 0).arg(dx < 0 ? tr("forward") : tr("aft")));
    }
    const double xb = t < cg ? state_.noseX : state_.tailX;
    const double ballast = std::abs(xb - t) > 1e-6 ? m * need / (xb - t) : 0;
    applyBallast_->setVisible(!done && ballast > 0);
    applyBallast_->setText(tr("Or add %1 g ballast at the %2").arg(ballast * 1000, 0, 'f', 0).arg(t < cg ? tr("nose") : tr("tail")));

    // without each removable item, from the current positions
    QString d = QStringLiteral("<table><tr><td class='dim'>%1</td><td class='dim'>%2</td><td class='dim'>%3</td></tr>")
                    .arg(tr("Without"), tr("CG shift"), tr("Margin"));
    struct Drop { QString name; double shift, margin; bool in; };
    QVector<Drop> rows;
    for (int k = 0; k < state_.items.size(); ++k) {
        const auto &it = state_.items[k];
        if (!it.movable || it.ballast) continue;
        double mm2 = 0, mx = 0;
        for (int j = 0; j < state_.items.size(); ++j)
            if (j != k) mm2 += state_.items[j].kg, mx += state_.items[j].kg * state_.items[j].x;
        if (mm2 <= 0) continue;
        const double c2 = mx / mm2, sm2 = (state_.xNp - c2) / state_.mac;
        rows << Drop{shortName(it.name), (c2 - cg) * 1000, sm2, c2 >= state_.lo && c2 <= state_.hi};
    }
    std::sort(rows.begin(), rows.end(), [](const Drop &a, const Drop &b) { return std::abs(a.shift) > std::abs(b.shift); });
    for (const Drop &r : rows)
        d += QStringLiteral("<tr><td>%1</td><td>%2 mm</td><td class='%3'>%4 %</td></tr>")
                 .arg(r.name.toHtmlEscaped())
                 .arg(r.shift, 0, 'f', 0)
                 .arg(r.margin < 0 ? QStringLiteral("bad") : (r.in ? QStringLiteral("ok") : QStringLiteral("warn")))
                 .arg(r.margin * 100, 0, 'f', 1);
    drops_->setHtml(d + QStringLiteral("</table>"));

    // the same what-if from the command line
    QStringList moves;
    for (const auto &i : state_.items)
        if (!i.ballast && std::abs(i.x - i.x0) > 1e-4) moves << QStringLiteral("--move \"%1=%2\"").arg(i.name).arg(i.x, 0, 'f', 3);
    movesHint_->setText(moves.isEmpty() ? tr("Drag the battery or any payload along the fuselage. Grey dots are the airframe's own masses.")
                                        : tr("Same what-if on the command line: python -m swarmnet.design balance %1 %2")
                                              .arg(code_.isEmpty() ? QStringLiteral("--stdin") : code_, moves.join(QLatin1Char(' '))));
}
