#include "Plate.h"

#include "Theme.h"

#include <QEnterEvent>
#include <QHBoxLayout>
#include <QLabel>
#include <QLinearGradient>
#include <QPainter>
#include <QPainterPath>
#include <QVBoxLayout>

namespace {
constexpr int kTitleH = 44;
}

Plate::Plate(const QString &index, const QString &title, QWidget *parent) : QFrame(parent) {
    setAttribute(Qt::WA_TranslucentBackground);
    index_ = new QLabel(index);
    index_->setFont(theme::ui(8.5, 600));
    index_->setAlignment(Qt::AlignCenter);
    index_->setStyleSheet(QStringLiteral("color: %1; background: rgba(255,255,255,16); border: 1px solid rgba(255,255,255,34);"
                                         " border-radius: 9px; padding: 2px 8px;")
                              .arg(theme::kBone.name()));
    index_->setVisible(!index.isEmpty());
    title_ = new QLabel(theme::humanizeLabel(title));
    title_->setFont(theme::ui(11.5, 600));
    title_->setStyleSheet(QStringLiteral("color: %1;").arg(theme::kBone.name()));
    status_ = new QLabel;
    status_->setFont(theme::ui(9.0, 500));
    status_->setStyleSheet(QStringLiteral("color: %1;").arg(theme::kDim.name()));
    auto *head = new QHBoxLayout;
    head->setContentsMargins(18, 0, 18, 0);
    head->setSpacing(10);
    head->addWidget(index_);
    head->addWidget(title_);
    head->addStretch(1);
    head->addWidget(status_, 0, Qt::AlignVCenter);
    auto *headW = new QWidget;
    headW->setFixedHeight(kTitleH);
    headW->setLayout(head);
    body_ = new QVBoxLayout;
    body_->setContentsMargins(16, 10, 16, 16);
    body_->setSpacing(8);
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(1, 1, 1, 1);
    lay->setSpacing(0);
    lay->addWidget(headW);
    lay->addLayout(body_, 1);
}

void Plate::setStatus(const QString &text) { status_->setText(theme::humanizeLabel(text)); }
void Plate::setTitle(const QString &text) { title_->setText(theme::humanizeLabel(text)); }

void Plate::setAttention(bool on) {
    attention_ = on;
    status_->setStyleSheet(on ? QStringLiteral("color: #FFFFFF; background: %1; border-radius: 10px; padding: 2px 10px; font-weight: 600;")
                                    .arg(theme::kBrandDeep.name())
                              : QStringLiteral("color: %1;").arg(theme::kDim.name()));
    update();
}

void Plate::enterEvent(QEnterEvent *e) {
    hovered_ = true;
    update();
    QFrame::enterEvent(e);
}

void Plate::leaveEvent(QEvent *e) {
    hovered_ = false;
    update();
    QFrame::leaveEvent(e);
}

void Plate::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    const QPainterPath shape = theme::panelPath(r, theme::kRadiusPanel);
    theme::paintGlass(p, this, shape, true, hovered_);
    if (attention_) {
        p.setPen(QPen(theme::alpha(theme::kAcid, 165), 1.2));
        p.setBrush(Qt::NoBrush);
        p.drawPath(shape);
    }
    // Calm gradient hairline under header that fades out before the rounded corners
    QLinearGradient sep(QPointF(r.left() + 18, 0), QPointF(r.right() - 18, 0));
    sep.setColorAt(0.0, QColor(255, 255, 255, 0));
    sep.setColorAt(0.12, QColor(255, 255, 255, 20));
    sep.setColorAt(0.88, QColor(255, 255, 255, 20));
    sep.setColorAt(1.0, QColor(255, 255, 255, 0));
    p.setPen(QPen(QBrush(sep), 1.0));
    p.drawLine(QPointF(r.left() + 18, r.top() + kTitleH), QPointF(r.right() - 18, r.top() + kTitleH));
}
