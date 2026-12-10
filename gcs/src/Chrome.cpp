#include "Chrome.h"

#include <QEvent>
#include <QHelpEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QTextLayout>
#include <QToolTip>
#include <cmath>

using namespace theme;

namespace {
const QColor kRail(0x0C, 0x0E, 0x0F);
const QColor kHair(0x1F, 0x23, 0x26);
constexpr int kBtn = 40, kPitch = 48, kTop = 74;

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
    p.drawRoundedRect(r.adjusted(0.5, 0.5, -0.5, -0.5), 3, 3);
    drawIcon(p, r.adjusted(5, 5, -5, -5), icon, ink, 1.4);
    p.restore();
}
}  // namespace

// ---------------------------------------------------------------- icon rail
IconRail::IconRail(QWidget *parent) : QWidget(parent) {
    setMouseTracking(true);
    setFixedWidth(64);
    setAttribute(Qt::WA_OpaquePaintEvent);
}

void IconRail::addArea(Icon icon, const QString &tip) {
    areas_.append({icon, tip});
    update();
}

void IconRail::addTool(Icon icon, const QString &tip) {
    tools_.append({icon, tip});
    update();
}

void IconRail::setCurrent(int area) {
    current_ = area;
    update();
}

QRect IconRail::areaRect(int i) const { return {12, kTop + i * kPitch, kBtn, kBtn}; }

QRect IconRail::toolRect(int t) const { return {12, height() - 14 - kBtn - t * kPitch, kBtn, kBtn}; }

int IconRail::hit(const QPoint &pos) const {
    for (int i = 0; i < areas_.size(); ++i)
        if (areaRect(i).contains(pos)) return i;
    for (int t = 0; t < tools_.size(); ++t)
        if (toolRect(t).contains(pos)) return 1000 + t;
    return -1;
}

bool IconRail::event(QEvent *e) {
    if (e->type() == QEvent::ToolTip) {
        const auto *he = static_cast<QHelpEvent *>(e);
        const int h = hit(he->pos());
        const QString tip = h < 0 ? QString() : h >= 1000 ? tools_[h - 1000].second : areas_[h].second;
        if (tip.isEmpty()) QToolTip::hideText();
        else QToolTip::showText(he->globalPos(), tip, this);
        return true;
    }
    return QWidget::event(e);
}

void IconRail::mouseMoveEvent(QMouseEvent *e) {
    const int h = hit(e->position().toPoint());
    if (h != hover_) {
        hover_ = h;
        setCursor(h >= 0 ? Qt::PointingHandCursor : Qt::ArrowCursor);
        update();
    }
}

void IconRail::mousePressEvent(QMouseEvent *e) {
    const int h = hit(e->position().toPoint());
    if (h >= 1000) emit toolClicked(h - 1000);
    else if (h >= 0) emit areaChosen(h);
}

void IconRail::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), kRail);
    p.setPen(QPen(kHair, 1));
    p.drawLine(QPointF(width() - 0.5, 0), QPointF(width() - 0.5, height()));
    drawMark(p, QRectF(14, 14, 36, 36));
    p.setPen(QPen(kHair, 1));
    p.drawLine(QPointF(16, 62.5), QPointF(width() - 16, 62.5));
    auto button = [&](const QRect &r, Icon icon, bool on, bool hover) {
        const QRectF b = QRectF(r).adjusted(0.5, 0.5, -0.5, -0.5);
        if (on) {
            p.setPen(QPen(alpha(kAcid, 150), 1));
            p.setBrush(alpha(kAcid, 30));
            p.drawRoundedRect(b, 4, 4);
            p.setPen(Qt::NoPen);
            p.setBrush(kAcid);
            p.drawRect(QRectF(0, r.top() + 10, 2.5, r.height() - 20));  // the marker on the rail's edge
        } else if (hover) {
            p.setPen(QPen(kLine, 1));
            p.setBrush(QColor(0x1A, 0x1D, 0x20));
            p.drawRoundedRect(b, 4, 4);
        }
        drawIcon(p, QRectF(r).adjusted(10, 10, -10, -10), icon, on ? kAcid : hover ? kBone : kDim, 1.5);
    };
    for (int i = 0; i < areas_.size(); ++i) button(areaRect(i), areas_[i].first, i == current_, hover_ == i);
    if (!tools_.isEmpty()) {
        const double y = toolRect(tools_.size() - 1).top() - 10.5;
        p.setPen(QPen(kHair, 1));
        p.drawLine(QPointF(16, y), QPointF(width() - 16, y));
    }
    for (int t = 0; t < tools_.size(); ++t) button(toolRect(t), tools_[t].first, false, hover_ == 1000 + t);
}

// ---------------------------------------------------------------- chip bar
ChipBar::ChipBar(QWidget *parent) : QWidget(parent) {}

void ChipBar::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const double h = 28, top = (height() - h) / 2;
    double x = 6;
    p.setFont(ui(9, 500));
    p.setPen(kDim);
    const QString brand = QStringLiteral("SWARMNET");
    p.drawText(QRectF(x, 0, 200, height()), Qt::AlignVCenter | Qt::AlignLeft, brand);
    x += QFontMetricsF(p.font()).horizontalAdvance(brand) + 10;
    p.setPen(QPen(kLine, 1));
    p.drawLine(QPointF(x, top + 6), QPointF(x - 0.0 + 6, top + h - 6));
    x += 16;
    if (!title_.isEmpty()) {
        const double cap = 12.5;
        x += drawDisplay(p, QPointF(x, (height() - cap) / 2), title_, cap, kBone) + 22;
    }
    for (const auto &[label, value, colour] : chips_) {
        p.setFont(ui(8.5, 500));
        const double w = QFontMetricsF(ui(8.5, 500)).horizontalAdvance(label.toUpper()) + QFontMetricsF(ui(9.5, 500)).horizontalAdvance(value) + 36;
        if (x + w > width() - 4) break;  // a narrow window drops chips from the right
        x += drawChip(p, QPointF(x, top), label, value, colour, h) + 8;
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

QSize MissionCard::sizeHint() const { return {290, 78 + int(rows_.size()) * 26 + 10}; }

void MissionCard::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    paintGlass(p, this, panelPath(r, 5, 14));
    const double pad = 16;
    p.setFont(ui(8.5, 500));
    p.setPen(kDim);
    p.drawText(QRectF(pad, 12, 160, 16), Qt::AlignLeft | Qt::AlignVCenter, tr("MISSION"));
    if (!phase_.isEmpty()) {  // the phase, as a tag at the top right
        p.setFont(ui(8, 600));
        const double w = QFontMetricsF(p.font()).horizontalAdvance(phase_) + 14;
        const QRectF tag(r.right() - 22 - w, 11, w, 18);
        p.setPen(QPen(alpha(phaseColor_, 170), 1));
        p.setBrush(alpha(phaseColor_, 36));
        p.drawRoundedRect(tag, 2, 2);
        p.setPen(phaseColor_);
        p.drawText(tag, Qt::AlignCenter, phase_);
    }
    const double cap = 15;
    QString title = tr("OP: %1").arg(name_.isEmpty() ? tr("NO MISSION") : name_.toUpper());
    const QFont df = displayFont(cap);
    title = QFontMetricsF(df).elidedText(title, Qt::ElideRight, r.width() - 2 * pad);
    drawDisplay(p, QPointF(pad, 36), title, cap, kBone);
    p.setPen(QPen(QColor(255, 255, 255, 22), 1));
    p.drawLine(QPointF(pad, 66.5), QPointF(r.right() - pad, 66.5));
    double y = 74;
    for (const auto &[label, value, colour] : rows_) {
        const QRectF row(pad, y, r.width() - 2 * pad, 26);
        p.setFont(ui(9.5));
        p.setPen(kDim);
        p.drawText(row, Qt::AlignLeft | Qt::AlignVCenter, label);
        p.setFont(ui(10, 500));
        p.setPen(colour);
        p.drawText(row, Qt::AlignRight | Qt::AlignVCenter, value);
        y += 26;
    }
}

// ---------------------------------------------------------------- assistant
namespace {
constexpr double kHead = 104;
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
    const int lines = brief_.isEmpty() ? 1 : int(wrap(brief_, ui(9.5), w - 32 - 2, 4).size());
    return int(kHead + 14 + 20 + lines * 17 + 18 + 20 + std::max<qsizetype>(1, insights_.size()) * 30 + 12);
}

QSize AssistantPanel::sizeHint() const { return {290, heightForWidth(290)}; }

void AssistantPanel::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    const QPainterPath shape = panelPath(r, 5, 14);
    paintGlass(p, this, shape);
    // the mint head: a gradient field with a wireframe globe drawn into it
    {
        p.save();
        QPainterPath head;
        head.addRect(QRectF(r.left(), r.top(), r.width(), kHead));
        p.setClipPath(shape.intersected(head));
        QLinearGradient g(r.topLeft(), QPointF(r.right(), r.top() + kHead));
        g.setColorAt(0, hover_ ? QColor(0xA6, 0xFC, 0xB6) : kAcid);
        g.setColorAt(1, QColor(0x4F, 0xC9, 0x6E));
        p.fillRect(QRectF(r.left(), r.top(), r.width(), kHead), g);
        const QPointF c(r.right() - 34, r.top() + kHead * 0.78);
        const double R = 66;
        p.setPen(QPen(QColor(17, 19, 21, 38), 1));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(c, R, R);
        for (int i = 1; i < 6; ++i) {  // meridians
            const double k = R * std::cos(M_PI * i / 6.0);
            p.drawEllipse(c, std::abs(k), R);
        }
        for (int i = -2; i <= 2; ++i) {  // parallels, tilted a little
            const double y = R * i / 3.0, half = std::sqrt(std::max(0.0, R * R - y * y));
            p.drawEllipse(QPointF(c.x(), c.y() + y), half, half * 0.22);
        }
        p.restore();
        drawIcon(p, QRectF(r.left() + 14, r.top() + 14, 20, 20), Icon::Spark, kVoid, 1.6);
        p.setFont(ui(11.5, 600));
        p.setPen(kVoid);
        p.drawText(QPointF(r.left() + 42, r.top() + 29), tr("AI ASSISTANT"));
        drawSquareButton(p, QRectF(r.right() - 40, r.top() + 12, 26, 26), Icon::Expand, QColor(17, 19, 21, 120), kVoid);
        p.setFont(ui(9.5, 500));
        p.setPen(QColor(17, 19, 21, 190));
        p.drawText(QRectF(r.left() + 16, r.top() + 50, r.width() - 32, 18), Qt::AlignLeft | Qt::AlignVCenter,
                   agent_.isEmpty() ? tr("Local model off") : agent_);
        // the state dot and a call to action
        p.setPen(Qt::NoPen);
        p.setBrush(agentOn_ ? kVoid : QColor(17, 19, 21, 90));
        p.drawEllipse(QPointF(r.left() + 20, r.top() + 82), 3, 3);
        p.setFont(ui(9, 600));
        p.setPen(kVoid);
        p.drawText(QPointF(r.left() + 30, r.top() + 86), tr("ASK IN THE CONSOLE"));
    }
    const double pad = 16;
    double y = r.top() + kHead + 14;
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
        const QRectF row(pad, y + 2, r.width() - 2 * pad, 26);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(255, 255, 255, 10));
        p.drawRoundedRect(row, 3, 3);
        p.setBrush(colour);
        p.drawRect(QRectF(row.left(), row.top() + 5, 2, row.height() - 10));
        p.setFont(ui(8.5, 500));
        const double tw = QFontMetricsF(p.font()).horizontalAdvance(time) + 12;
        const QRectF chip(row.left() + 9, row.top() + 5, tw, row.height() - 10);
        p.setPen(QPen(kLine, 1));
        p.setBrush(Qt::NoBrush);
        p.drawRoundedRect(chip, 2, 2);
        p.setPen(kDim);
        p.drawText(chip, Qt::AlignCenter, time);
        p.setFont(ui(9.5));
        p.setPen(kBone);
        const QRectF tr_(chip.right() + 8, row.top(), row.right() - chip.right() - 14, row.height());
        p.drawText(tr_, Qt::AlignLeft | Qt::AlignVCenter, QFontMetricsF(p.font()).elidedText(text, Qt::ElideRight, tr_.width()));
        y += 30;
    }
}
