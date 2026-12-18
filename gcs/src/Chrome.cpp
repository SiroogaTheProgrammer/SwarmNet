#include "Chrome.h"

#include <QEvent>
#include <QHelpEvent>
#include <QLinearGradient>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QTextLayout>
#include <QToolTip>
#include <algorithm>
#include <cmath>

using namespace theme;

namespace {
constexpr int kBtn = 42, kPitch = 48, kTop = 78;

// lines of `text` wrapped to `width`, at most `maxLines` (the last one elided)
QStringList wrap(const QString &text, const QFont &font, double width, int maxLines) {
    QStringList out;
    QTextLayout layout(text, font);
    layout.beginLayout();
    for (;;) {
        QTextLine line = layout.createLine();
        if (!line.isValid()) break;
        line.setLineWidth(width);
        out << text.mid(line.textStart(), line.textLength()).trimmed();
    }
    layout.endLayout();
    if (out.size() > maxLines) {
        out = out.mid(0, maxLines);
        out.last() = QFontMetricsF(font).elidedText(out.last() + QStringLiteral(" …"), Qt::ElideRight, width);
    }
    return out;
}

void drawSquareButton(QPainter &p, const QRectF &r, Icon icon, const QColor &line, const QColor &ink) {
    p.save();
    p.setPen(QPen(line, 1));
    p.setBrush(Qt::NoBrush);
    p.drawRoundedRect(r.adjusted(0.5, 0.5, -0.5, -0.5), 8, 8);
    drawIcon(p, r.adjusted(5, 5, -5, -5), icon, ink, 1.4);
    p.restore();
}
}  // namespace

// ---------------------------------------------------------------- icon rail
IconRail::IconRail(QWidget *parent) : QWidget(parent) {
    setMouseTracking(true);
    setFixedWidth(70);
    setAttribute(Qt::WA_TranslucentBackground);
    animTimer_.setInterval(16);
    connect(&animTimer_, &QTimer::timeout, this, &IconRail::stepAnim);
}

void IconRail::addArea(Icon icon, const QString &tip) {
    areas_.append({icon, tip});
    if (!activeYInit_ && current_ >= 0 && areas_.size() > current_) {
        activeY_ = areaRect(current_).top();
        activeYInit_ = true;
    }
    update();
}

void IconRail::addTool(Icon icon, const QString &tip) {
    tools_.append({icon, tip});
    update();
}

void IconRail::setCurrent(int area) {
    if (area == current_ && activeYInit_) return;
    const bool fromNone = current_ < 0;
    current_ = area;
    if (area < 0) {  // nothing in the rail is shown (Home, from the logo)
        update();
        return;
    }
    if (fromNone) activeYInit_ = false;  // appear in place rather than glide from the last area
    const double target = areaRect(current_).top();
    if (!activeYInit_ || reducedMotion()) {
        activeY_ = target;
        activeYInit_ = true;
        update();
    } else {
        startAnim();
    }
}

QRect IconRail::areaRect(int i) const { return {14, kTop + i * kPitch, kBtn, kBtn}; }

QRect IconRail::toolRect(int t) const { return {14, height() - 18 - kBtn - t * kPitch, kBtn, kBtn}; }

QRect IconRail::logoRect() const { return {14, 15, kBtn, kBtn}; }

QRect IconRail::hitRect(int h) const { return h == kLogo ? logoRect() : h >= 1000 ? toolRect(h - 1000) : areaRect(h); }

int IconRail::hit(const QPoint &pos) const {
    if (logoRect().contains(pos)) return kLogo;
    for (int i = 0; i < areas_.size(); ++i)
        if (areaRect(i).contains(pos)) return i;
    for (int t = 0; t < tools_.size(); ++t)
        if (toolRect(t).contains(pos)) return 1000 + t;
    return -1;
}

void IconRail::startAnim() {
    if (reducedMotion()) {
        if (current_ >= 0) activeY_ = areaRect(current_).top();
        hoverAlpha_ = hover_ >= 0 ? 1.0 : 0.0;
        if (hover_ >= 0) hoverY_ = hitRect(hover_).top();
        animTimer_.stop();
        update();
        return;
    }
    if (!animTimer_.isActive()) animTimer_.start();
}

void IconRail::stepAnim() {
    bool settled = true;
    if (current_ >= 0) {
        const double targetY = areaRect(current_).top();
        const double dy = targetY - activeY_;
        if (std::abs(dy) > 0.35) {
            activeY_ += dy * 0.24;
            settled = false;
        } else {
            activeY_ = targetY;
        }
    }
    const double targetHoverA = hover_ >= 0 ? 1.0 : 0.0;
    const double da = targetHoverA - hoverAlpha_;
    if (std::abs(da) > 0.02) {
        hoverAlpha_ += da * 0.28;
        settled = false;
    } else {
        hoverAlpha_ = targetHoverA;
    }
    if (hover_ >= 0) {
        const double hy = hitRect(hover_).top();
        const double dhy = hy - hoverY_;
        if (std::abs(dhy) > 0.35) {
            hoverY_ += dhy * 0.32;
            settled = false;
        } else {
            hoverY_ = hy;
        }
    }
    if (settled) animTimer_.stop();
    update();
}

bool IconRail::event(QEvent *e) {
    if (e->type() == QEvent::ToolTip) {
        const auto *he = static_cast<QHelpEvent *>(e);
        const int h = hit(he->pos());
        const QString tip = h < 0 ? QString() : h == kLogo ? logoTip_ : h >= 1000 ? tools_[h - 1000].second : areas_[h].second;
        if (tip.isEmpty()) QToolTip::hideText();
        else QToolTip::showText(he->globalPos(), tip, this);
        return true;
    }
    return QWidget::event(e);
}

void IconRail::mouseMoveEvent(QMouseEvent *e) {
    const int h = hit(e->position().toPoint());
    if (h != hover_) {
        const bool wasNone = hover_ < 0;
        hover_ = h;
        setCursor(h >= 0 ? Qt::PointingHandCursor : Qt::ArrowCursor);
        if (h >= 0 && (wasNone || reducedMotion())) {
            hoverY_ = hitRect(h).top();
        }
        startAnim();
    }
}

void IconRail::leaveEvent(QEvent *) {
    if (hover_ >= 0) {
        hover_ = -1;
        setCursor(Qt::ArrowCursor);
        startAnim();
    }
}

void IconRail::mousePressEvent(QMouseEvent *e) {
    const int h = hit(e->position().toPoint());
    if (h == kLogo) emit homeClicked();
    else if (h >= 1000) emit toolClicked(h - 1000);
    else if (h >= 0) emit areaChosen(h);
}

void IconRail::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);

    // Floating rounded liquid-glass rail capsule
    const QRectF capsule(6.5, 8.5, width() - 13.0, height() - 17.0);
    paintGlass(p, this, panelPath(capsule, kRadiusPanel), true, hover_ >= 0);

    // SwarmNet mark at top: it opens Home
    if (hover_ == kLogo || current_ < 0) {
        p.setPen(QPen(QColor(255, 255, 255, hover_ == kLogo ? 60 : 40), 1));
        p.setBrush(QColor(255, 255, 255, hover_ == kLogo ? 26 : 14));
        p.drawRoundedRect(QRectF(logoRect()).adjusted(0.5, 0.5, -0.5, -0.5), kRadiusControl + 2.0, kRadiusControl + 2.0);
    }
    drawMark(p, QRectF(17, 18, 36, 36));
    p.setPen(QPen(QColor(255, 255, 255, 20), 1));
    p.drawLine(QPointF(18, 66.5), QPointF(width() - 18, 66.5));

    // Smoothly gliding hover pill
    if (hoverAlpha_ > 0.01 && hover_ != current_ && hover_ != kLogo) {
        const QRectF hb(14.5, hoverY_ + 0.5, kBtn - 1.0, kBtn - 1.0);
        p.setPen(QPen(QColor(255, 255, 255, int(34 * hoverAlpha_)), 1));
        p.setBrush(QColor(255, 255, 255, int(18 * hoverAlpha_)));
        p.drawRoundedRect(hb, kRadiusControl, kRadiusControl);
    }

    // Smoothly gliding active liquid pill indicator (clean frosted silver-white glass)
    if (current_ >= 0 && current_ < areas_.size()) {
        const double ay = activeYInit_ ? activeY_ : double(areaRect(current_).top());
        const QRectF ab(14.5, ay + 0.5, kBtn - 1.0, kBtn - 1.0);
        QLinearGradient ag(ab.topLeft(), ab.bottomLeft());
        ag.setColorAt(0.0, QColor(255, 255, 255, 36));
        ag.setColorAt(1.0, QColor(255, 255, 255, 18));
        p.setPen(QPen(QColor(255, 255, 255, 68), 1.0));
        p.setBrush(ag);
        p.drawRoundedRect(ab, kRadiusControl + 2.0, kRadiusControl + 2.0);
    }

    for (int i = 0; i < areas_.size(); ++i) {
        const QRect r = areaRect(i);
        const bool on = i == current_;
        const bool hov = hover_ == i;
        drawIcon(p, QRectF(r).adjusted(11, 11, -11, -11), areas_[i].first, on ? Qt::white : hov ? kBone : kDim, 1.55);
    }

    if (!tools_.isEmpty()) {
        const double y = toolRect(tools_.size() - 1).top() - 10.5;
        p.setPen(QPen(QColor(255, 255, 255, 20), 1));
        p.drawLine(QPointF(18, y), QPointF(width() - 18, y));
    }
    for (int t = 0; t < tools_.size(); ++t) {
        const QRect r = toolRect(t);
        const bool hov = hover_ == 1000 + t;
        drawIcon(p, QRectF(r).adjusted(11, 11, -11, -11), tools_[t].first, hov ? kBone : kDim, 1.55);
    }
}

// ---------------------------------------------------------------- chip bar
ChipBar::ChipBar(QWidget *parent) : QWidget(parent) {
    setAttribute(Qt::WA_TranslucentBackground);
}

void ChipBar::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const double h = 28, top = (height() - h) / 2;
    double x = 8;
    p.setFont(ui(10.0, 600));
    p.setPen(kDim);
    const QString brand = QStringLiteral("SwarmNet");
    p.drawText(QRectF(x, 0, 200, height()), Qt::AlignVCenter | Qt::AlignLeft, brand);
    x += QFontMetricsF(p.font()).horizontalAdvance(brand) + 12;
    // Quiet dot separator
    p.setPen(Qt::NoPen);
    p.setBrush(alpha(kDim, 120));
    p.drawEllipse(QPointF(x, height() * 0.5), 2.0, 2.0);
    x += 14;
    if (!title_.isEmpty()) {
        const double cap = 12.5;
        x += drawDisplay(p, QPointF(x, (height() - cap) / 2), title_, cap, kBone) + 22;
    }
    for (const auto &[label, value, colour] : chips_) {
        const QString lbl = humanizeLabel(label);
        const double w = QFontMetricsF(ui(8.8, 500)).horizontalAdvance(lbl)
                         + QFontMetricsF(ui(9.2, 500)).horizontalAdvance(value) + 42;
        if (x + w > width() - 4) break;
        x += drawChip(p, QPointF(x, top), lbl, value, colour, h) + 8;
    }
}

// ---------------------------------------------------------------- mission card
MissionCard::MissionCard(QWidget *parent) : QWidget(parent) {
    setAttribute(Qt::WA_TranslucentBackground);
    setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
}

void MissionCard::setMission(const QString &name, const QString &phase, const QColor &phaseColor) {
    if (name == name_ && phase == phase_ && phaseColor == phaseColor_) return;
    name_ = name;
    phase_ = phase;
    phaseColor_ = phaseColor;
    update();
}

void MissionCard::setRows(const QList<std::tuple<QString, QString, QColor>> &rows) {
    const bool grow = rows.size() != rows_.size();
    rows_ = rows;
    if (grow) updateGeometry();
    update();
}

QSize MissionCard::sizeHint() const { return {296, 82 + int(rows_.size()) * 27 + 12}; }

void MissionCard::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    paintGlass(p, this, panelPath(r, kRadiusPanel));
    const double pad = 18;
    p.setFont(ui(9.0, 500));
    p.setPen(kDim);
    p.drawText(QRectF(pad, 14, 160, 16), Qt::AlignLeft | Qt::AlignVCenter, tr("Mission"));
    if (!phase_.isEmpty()) {
        const QString ph = humanizeLabel(phase_);
        p.setFont(ui(8.5, 600));
        const double w = QFontMetricsF(p.font()).horizontalAdvance(ph) + 16;
        const QRectF tag(r.right() - pad - w, 12, w, 20);
        p.setPen(QPen(alpha(phaseColor_, 160), 1));
        p.setBrush(alpha(phaseColor_, 34));
        p.drawRoundedRect(tag, 10, 10);
        p.setPen(phaseColor_);
        p.drawText(tag, Qt::AlignCenter, ph);
    }
    const double cap = 15;
    QString title = name_.isEmpty() ? tr("No active mission") : humanizeLabel(name_);
    const QFont df = displayFont(cap);
    title = QFontMetricsF(df).elidedText(title, Qt::ElideRight, r.width() - 2 * pad);
    drawDisplay(p, QPointF(pad, 38), title, cap, kBone);
    p.setPen(QPen(QColor(255, 255, 255, 20), 1));
    p.drawLine(QPointF(pad, 68.5), QPointF(r.right() - pad, 68.5));
    double y = 76;
    for (const auto &[label, value, colour] : rows_) {
        const QRectF row(pad, y, r.width() - 2 * pad, 27);
        p.setFont(ui(9.5));
        p.setPen(kDim);
        p.drawText(row, Qt::AlignLeft | Qt::AlignVCenter, label);
        p.setFont(ui(10, 500));
        p.setPen(colour);
        p.drawText(row, Qt::AlignRight | Qt::AlignVCenter, value);
        y += 27;
    }
}

// ---------------------------------------------------------------- assistant
namespace {
constexpr double kHead = 106;
}

AssistantPanel::AssistantPanel(QWidget *parent) : QWidget(parent) {
    setAttribute(Qt::WA_TranslucentBackground);
    setCursor(Qt::PointingHandCursor);
    QSizePolicy sp(QSizePolicy::Fixed, QSizePolicy::Preferred);
    sp.setHeightForWidth(true);
    setSizePolicy(sp);
    setToolTip(tr("Open the console to ask the assistant (F2)"));
}

void AssistantPanel::setAgent(const QString &state, bool on) {
    agent_ = state;
    agentOn_ = on;
    update();
}

void AssistantPanel::setBrief(const QString &brief) {
    if (brief == brief_) return;
    brief_ = brief;
    updateGeometry();
    update();
}

void AssistantPanel::setInsights(const QList<std::tuple<QString, QString, QColor>> &items) {
    const bool grow = items.size() != insights_.size();
    insights_ = items;
    if (grow) updateGeometry();
    update();
}

int AssistantPanel::heightForWidth(int w) const {
    const int lines = brief_.isEmpty() ? 1 : int(wrap(brief_, ui(9.5), w - 36 - 2, 4).size());
    return int(kHead + 16 + 20 + lines * 17 + 18 + 20 + std::max<qsizetype>(1, insights_.size()) * 32 + 14);
}

QSize AssistantPanel::sizeHint() const { return {296, heightForWidth(296)}; }

void AssistantPanel::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    const QPainterPath shape = panelPath(r, kRadiusPanel);
    paintGlass(p, this, shape, true, hover_);
    // Smoked dark glass crown with a single restrained Launch Blue sparkle orb (DigiLaunch AI bar)
    {
        p.save();
        QPainterPath head;
        head.addRect(QRectF(r.left(), r.top(), r.width(), kHead));
        p.setClipPath(shape.intersected(head));
        QLinearGradient g(r.topLeft(), QPointF(r.right(), r.top() + kHead));
        g.setColorAt(0, hover_ ? QColor(0x28, 0x2B, 0x33, 210) : QColor(0x20, 0x23, 0x2A, 200));
        g.setColorAt(1, QColor(0x16, 0x18, 0x1E, 215));
        p.fillRect(QRectF(r.left(), r.top(), r.width(), kHead), g);
        const QPointF c(r.right() - 34, r.top() + kHead * 0.78);
        const double R = 66;
        p.setPen(QPen(QColor(255, 255, 255, 18), 1));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(c, R, R);
        for (int i = 1; i < 6; ++i) {
            const double k = R * std::cos(M_PI * i / 6.0);
            p.drawEllipse(c, std::abs(k), R);
        }
        p.restore();
        // Small Launch Blue sparkle orb (only colour accent in the card header)
        p.setPen(Qt::NoPen);
        p.setBrush(alpha(kAcid, 42));
        p.drawEllipse(QRectF(r.left() + 14, r.top() + 13, 28, 28));
        drawIcon(p, QRectF(r.left() + 19, r.top() + 18, 18, 18), Icon::Spark, kAcid, 1.6);
        p.setFont(ui(11.5, 600));
        p.setPen(kBone);
        p.drawText(QPointF(r.left() + 50, r.top() + 31), tr("AI Assistant"));
        drawSquareButton(p, QRectF(r.right() - 42, r.top() + 14, 26, 26), Icon::Expand, QColor(255, 255, 255, 42), kBone);
        p.setFont(ui(9.5, 500));
        p.setPen(kDim);
        p.drawText(QRectF(r.left() + 18, r.top() + 52, r.width() - 36, 18), Qt::AlignLeft | Qt::AlignVCenter,
                   agent_.isEmpty() ? tr("Local model off") : agent_);
        p.setPen(Qt::NoPen);
        p.setBrush(agentOn_ ? kSuccess : QColor(255, 255, 255, 70));
        p.drawEllipse(QPointF(r.left() + 22, r.top() + 84), 3.2, 3.2);
        p.setFont(ui(9, 600));
        p.setPen(kBone);
        p.drawText(QPointF(r.left() + 32, r.top() + 88), tr("Ask in the console"));
    }
    const double pad = 18;
    double y = r.top() + kHead + 16;
    auto heading = [&](const QString &text) {
        p.setFont(ui(9.5, 600));
        p.setPen(kBone);
        p.drawText(QRectF(pad, y, r.width() - 2 * pad, 18), Qt::AlignLeft | Qt::AlignVCenter, text);
        y += 20;
    };
    heading(tr("Mission brief"));
    p.setFont(ui(9.5));
    p.setPen(kDim);
    const QStringList lines = brief_.isEmpty() ? QStringList{tr("No scenario running.")} : wrap(brief_, ui(9.5), r.width() - 2 * pad - 2, 4);
    for (const QString &l : lines) {
        p.drawText(QRectF(pad, y, r.width() - 2 * pad, 17), Qt::AlignLeft | Qt::AlignVCenter, l);
        y += 17;
    }
    y += 18;
    p.setPen(QPen(QColor(255, 255, 255, 20), 1));
    p.drawLine(QPointF(pad, y - 9.5), QPointF(r.right() - pad, y - 9.5));
    heading(tr("Live insights"));
    if (insights_.isEmpty()) {
        p.setFont(ui(9.5));
        p.setPen(kDim);
        p.drawText(QRectF(pad, y, r.width() - 2 * pad, 26), Qt::AlignLeft | Qt::AlignVCenter, tr("Nothing to report."));
    }
    for (const auto &[time, text, colour] : insights_) {
        const QRectF row(pad, y + 2, r.width() - 2 * pad, 28);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(255, 255, 255, 11));
        p.drawRoundedRect(row, kRadiusSmall, kRadiusSmall);
        p.setBrush(colour);
        p.drawRoundedRect(QRectF(row.left() + 2, row.top() + 6, 2.5, row.height() - 12), 1.25, 1.25);
        p.setFont(ui(8.5, 500));
        const double tw = QFontMetricsF(p.font()).horizontalAdvance(time) + 12;
        const QRectF chip(row.left() + 10, row.top() + 6, tw, row.height() - 12);
        p.setPen(QPen(QColor(255, 255, 255, 28), 1));
        p.setBrush(Qt::NoBrush);
        p.drawRoundedRect(chip, 7, 7);
        p.setPen(kDim);
        p.drawText(chip, Qt::AlignCenter, time);
        p.setFont(ui(9.5));
        p.setPen(kBone);
        const QRectF tr_(chip.right() + 8, row.top(), row.right() - chip.right() - 14, row.height());
        p.drawText(tr_, Qt::AlignLeft | Qt::AlignVCenter, QFontMetricsF(p.font()).elidedText(text, Qt::ElideRight, tr_.width()));
        y += 32;
    }
}
