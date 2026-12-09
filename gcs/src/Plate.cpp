#include "Plate.h"

#include "Theme.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QVBoxLayout>

namespace {
constexpr int kTitleH = 36;
}

Plate::Plate(const QString &index, const QString &title, QWidget *parent) : QFrame(parent) {
    index_ = new QLabel(index);
    index_->setFont(theme::mono(10.5, 500));
    index_->setStyleSheet(QStringLiteral("color: %1;").arg(theme::kAcid.name()));
    index_->setVisible(!index.isEmpty());
    title_ = new QLabel(title.toUpper());
    title_->setFont(theme::mono(11, 500));
    title_->setStyleSheet(QStringLiteral("color: %1; letter-spacing: 1px;").arg(theme::kBone.name()));
    status_ = new QLabel;
    status_->setFont(theme::mono(10));
    status_->setStyleSheet(QStringLiteral("color: %1;").arg(theme::kDim.name()));
    auto *head = new QHBoxLayout;
    head->setContentsMargins(12, 0, 12, 0);
    head->setSpacing(10);
    head->addWidget(index_);
    head->addWidget(title_);
    head->addStretch(1);
    head->addWidget(status_);
    auto *headW = new QWidget;
    headW->setFixedHeight(kTitleH);
    headW->setLayout(head);
    body_ = new QVBoxLayout;
    body_->setContentsMargins(10, 8, 10, 10);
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
    status_->setStyleSheet(QStringLiteral("color: %1;").arg((on ? theme::kAcid : theme::kDim).name()));
    update();
}

void Plate::paintEvent(QPaintEvent *) {
    QPainter p(this);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    p.fillRect(r, theme::kPanel);
    p.setPen(QPen(theme::kLine, 1));
    p.drawRect(r);
    p.drawLine(QPointF(r.left(), r.top() + kTitleH), QPointF(r.right(), r.top() + kTitleH));
    if (attention_) {  // hazard stripes behind the status, right side of the header
        p.save();
        const QRectF band(r.right() - 150, r.top() + 1, 149, kTitleH - 1);
        p.setClipRect(band);
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(Qt::NoPen);
        QColor stripe = theme::kAcid;
        stripe.setAlpha(55);
        p.setBrush(stripe);
        for (double x = band.left() - kTitleH; x < band.right(); x += 14) {
            QPolygonF s;
            s << QPointF(x, band.bottom()) << QPointF(x + 7, band.bottom()) << QPointF(x + 7 + kTitleH, band.top())
              << QPointF(x + kTitleH, band.top());
            p.drawPolygon(s);
        }
        p.restore();
    }
    // "+" ticks at the corners
    p.setPen(QPen(theme::kDim, 1));
    const double t = 5;
    for (QPointF c : {r.topLeft(), r.topRight(), r.bottomLeft(), r.bottomRight()}) {
        p.drawLine(c - QPointF(t, 0), c + QPointF(t, 0));
        p.drawLine(c - QPointF(0, t), c + QPointF(0, t));
    }
}
