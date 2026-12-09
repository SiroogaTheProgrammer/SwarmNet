#include "Theme.h"

#include <QFile>
#include <QFontDatabase>
#include <QHash>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QStackedWidget>

namespace theme {

static QString g_mono = QStringLiteral("DejaVu Sans Mono");

void loadFonts() {
    for (const char *f : {":/fonts/IBMPlexMono-Regular.ttf", ":/fonts/IBMPlexMono-Medium.ttf"}) {
        const int id = QFontDatabase::addApplicationFont(QString::fromLatin1(f));
        if (id >= 0) g_mono = QFontDatabase::applicationFontFamilies(id).value(0, g_mono);
    }
}

QFont mono(double pt, int weight) {
    QFont f(g_mono);
    f.setPointSizeF(pt);
    f.setWeight(QFont::Weight(weight));
    f.setStyleHint(QFont::Monospace);
    return f;
}

QFont ui(double pt, int weight) { return mono(pt, weight); }

QString styleSheet() {
    QFile f(QStringLiteral(":/theme.qss"));
    if (!f.open(QIODevice::ReadOnly)) return {};
    QString qss = QString::fromUtf8(f.readAll());
    qss.replace(QStringLiteral("@mono"), g_mono);
    return qss;
}

// ---------------------------------------------------------------- 5x7 dot matrix
static const QHash<QChar, QList<int>> &glyphs() {
    // each glyph: 7 rows, 5 bits per row (MSB = left)
    static const QHash<QChar, QList<int>> g = {
        {'0', {14, 17, 19, 21, 25, 17, 14}}, {'1', {4, 12, 4, 4, 4, 4, 14}},   {'2', {14, 17, 1, 2, 4, 8, 31}},
        {'3', {30, 1, 1, 14, 1, 1, 30}},     {'4', {2, 6, 10, 18, 31, 2, 2}},  {'5', {31, 16, 30, 1, 1, 17, 14}},
        {'6', {6, 8, 16, 30, 17, 17, 14}},   {'7', {31, 1, 2, 4, 8, 8, 8}},    {'8', {14, 17, 17, 14, 17, 17, 14}},
        {'9', {14, 17, 17, 15, 1, 2, 12}},   {':', {0, 4, 4, 0, 4, 4, 0}},     {'+', {0, 4, 4, 31, 4, 4, 0}},
        {'-', {0, 0, 0, 31, 0, 0, 0}},       {'.', {0, 0, 0, 0, 0, 12, 12}},   {'%', {24, 25, 2, 4, 8, 19, 3}},
        {'/', {1, 1, 2, 4, 8, 16, 16}},      {'_', {0, 0, 0, 0, 0, 0, 31}},    {' ', {0, 0, 0, 0, 0, 0, 0}},
        {'A', {14, 17, 17, 31, 17, 17, 17}}, {'B', {30, 17, 17, 30, 17, 17, 30}}, {'C', {14, 17, 16, 16, 16, 17, 14}},
        {'D', {30, 17, 17, 17, 17, 17, 30}}, {'E', {31, 16, 16, 30, 16, 16, 31}}, {'F', {31, 16, 16, 30, 16, 16, 16}},
        {'G', {14, 17, 16, 23, 17, 17, 15}}, {'H', {17, 17, 17, 31, 17, 17, 17}}, {'I', {14, 4, 4, 4, 4, 4, 14}},
        {'J', {7, 2, 2, 2, 2, 18, 12}},      {'K', {17, 18, 20, 24, 20, 18, 17}}, {'L', {16, 16, 16, 16, 16, 16, 31}},
        {'M', {17, 27, 21, 21, 17, 17, 17}}, {'N', {17, 17, 25, 21, 19, 17, 17}}, {'O', {14, 17, 17, 17, 17, 17, 14}},
        {'P', {30, 17, 17, 30, 16, 16, 16}}, {'Q', {14, 17, 17, 17, 21, 18, 13}}, {'R', {30, 17, 17, 30, 20, 18, 17}},
        {'S', {15, 16, 16, 14, 1, 1, 30}},   {'T', {31, 4, 4, 4, 4, 4, 4}},    {'U', {17, 17, 17, 17, 17, 17, 14}},
        {'V', {17, 17, 17, 17, 17, 10, 4}},  {'W', {17, 17, 17, 21, 21, 21, 10}}, {'X', {17, 17, 10, 4, 10, 17, 17}},
        {'Y', {17, 17, 10, 4, 4, 4, 4}},     {'Z', {31, 1, 2, 4, 8, 16, 31}},
    };
    return g;
}

double dotsWidth(const QString &text, double pitch) { return text.size() * 6 * pitch - pitch; }

double drawDots(QPainter &p, QPointF tl, const QString &text, double pitch, const QColor &on, const QColor &off) {
    p.save();
    p.setPen(Qt::NoPen);
    const double r = pitch * 0.34;
    double x = tl.x();
    for (QChar ch : text.toUpper()) {
        const QList<int> rows = glyphs().value(ch, glyphs().value(' '));
        for (int row = 0; row < 7; ++row)
            for (int col = 0; col < 5; ++col) {
                const bool lit = rows[row] & (1 << (4 - col));
                if (!lit && off.alpha() == 0) continue;
                p.setBrush(lit ? on : off);
                p.drawEllipse(QPointF(x + col * pitch + pitch / 2, tl.y() + row * pitch + pitch / 2), r, r);
            }
        x += 6 * pitch;
    }
    p.restore();
    return x - tl.x() - pitch;
}

DotLabel::DotLabel(double pitch, const QColor &color, QWidget *parent) : QWidget(parent), pitch_(pitch), color_(color) {
    setAttribute(Qt::WA_TranslucentBackground);
}

void DotLabel::setText(const QString &t) {
    if (t == text_) return;
    text_ = t;
    updateGeometry();
    update();
}

QSize DotLabel::sizeHint() const { return {int(dotsWidth(text_, pitch_)) + 4, int(7 * pitch_) + 4}; }

void DotLabel::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    drawDots(p, QPointF(2, (height() - 7 * pitch_) / 2), text_, pitch_, color_);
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
QCursor bigArrow() {
    const int s = 40;
    QPixmap pm(s, s);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    QPainterPath arrow;
    arrow.moveTo(3, 3);
    arrow.lineTo(3, 31);
    arrow.lineTo(11, 24);
    arrow.lineTo(17, 36);
    arrow.lineTo(22, 34);
    arrow.lineTo(16, 22);
    arrow.lineTo(27, 22);
    arrow.closeSubpath();
    p.setPen(QPen(Qt::black, 3));
    p.setBrush(kBone);
    p.drawPath(arrow);
    p.setPen(QPen(kAcid, 1.4));
    p.setBrush(Qt::NoBrush);
    p.drawPath(arrow);
    return QCursor(pm, 3, 3);
}

QCursor mapCrosshair() {
    const int s = 56, c = s / 2;
    QPixmap pm(s, s);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    auto stroke = [&](const QColor &col, double w) {
        p.setPen(QPen(col, w, Qt::SolidLine, Qt::SquareCap));
        // cross with a gap in the middle
        p.drawLine(QPointF(c, 4), QPointF(c, c - 7));
        p.drawLine(QPointF(c, c + 7), QPointF(c, s - 4));
        p.drawLine(QPointF(4, c), QPointF(c - 7, c));
        p.drawLine(QPointF(c + 7, c), QPointF(s - 4, c));
        // corner brackets
        const double b = 15, l = 6;
        for (int sx : {-1, 1})
            for (int sy : {-1, 1}) {
                const QPointF k(c + sx * b, c + sy * b);
                p.drawLine(k, k - QPointF(sx * l, 0));
                p.drawLine(k, k - QPointF(0, sy * l));
            }
    };
    stroke(QColor(0, 0, 0, 200), 4);
    stroke(kAcid, 1.8);
    p.setPen(Qt::NoPen);
    p.setBrush(kAcid);
    p.drawEllipse(QPointF(c, c), 1.8, 1.8);
    return QCursor(pm, c, c);
}

}  // namespace theme
