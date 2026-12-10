#include "Plate.h"

#include "Theme.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QVBoxLayout>

namespace {
constexpr int kTitleH = 40;
}

Plate::Plate(const QString &index, const QString &title, QWidget *parent) : QFrame(parent) {
    index_ = new QLabel(index);
    index_->setFont(theme::ui(9, 600));
    index_->setAlignment(Qt::AlignCenter);
    index_->setStyleSheet(QStringLiteral("color: %1; background: rgba(135,250,156,24); border: 1px solid rgba(135,250,156,110);"
                                         " border-radius: 3px; padding: 1px 6px;")
                              .arg(theme::kAcid.name()));
    index_->setVisible(!index.isEmpty());
    title_ = new QLabel(title.toUpper());
    title_->setFont(theme::ui(11.5, 600));
    title_->setStyleSheet(QStringLiteral("color: %1; letter-spacing: 0.5px;").arg(theme::kBone.name()));
    status_ = new QLabel;
    status_->setFont(theme::ui(9.5, 500));
    status_->setStyleSheet(QStringLiteral("color: %1;").arg(theme::kDim.name()));
    auto *head = new QHBoxLayout;
    head->setContentsMargins(14, 0, 22, 0);  // clear of the cut corner
    head->setSpacing(10);
    head->addWidget(index_);
    head->addWidget(title_);
    head->addStretch(1);
    head->addWidget(status_, 0, Qt::AlignVCenter);
    auto *headW = new QWidget;
    headW->setFixedHeight(kTitleH);
    headW->setLayout(head);
    body_ = new QVBoxLayout;
    body_->setContentsMargins(12, 8, 12, 12);
    body_->setSpacing(6);
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(1, 1, 1, 1);
    lay->setSpacing(0);
    lay->addWidget(headW);
    lay->addLayout(body_, 1);
}

void Plate::setStatus(const QString &text) { status_->setText(text.toUpper()); }
void Plate::setTitle(const QString &text) { title_->setText(text.toUpper()); }

void Plate::setAttention(bool on) {
    attention_ = on;
    // needs the operator: the status turns into a filled mint badge
    status_->setStyleSheet(on ? QStringLiteral("color: %1; background: %2; border-radius: 3px; padding: 2px 8px;")
                                    .arg(theme::kVoid.name(), theme::kAcid.name())
                              : QStringLiteral("color: %1;").arg(theme::kDim.name()));
    update();
}

void Plate::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    const QPainterPath shape = theme::panelPath(r, 5, 14);
    // frosted glass over the map; the plain panel colour anywhere else
    theme::paintGlass(p, this, shape);
    if (attention_) {
        p.setPen(QPen(theme::alpha(theme::kAcid, 150), 1));
        p.setBrush(Qt::NoBrush);
        p.drawPath(shape);
    }
    p.setPen(QPen(QColor(255, 255, 255, 22), 1));
    p.drawLine(QPointF(r.left() + 12, r.top() + kTitleH), QPointF(r.right() - 12, r.top() + kTitleH));
    if (attention_) {  // a mint bar on the left edge of the header
        p.setPen(Qt::NoPen);
        p.setBrush(theme::kAcid);
        p.drawRect(QRectF(r.left(), r.top() + 10, 2.5, kTitleH - 20));
    }
}
