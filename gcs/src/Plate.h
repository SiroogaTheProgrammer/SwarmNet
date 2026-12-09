#pragma once
// A "plate": the panel of the brutalist theme. Square frame, "+" ticks at the corners, a header
// with an index ("/01") in acid lime and the title in caps, an optional status at the right, and
// hazard stripes in the header while the plate needs the operator's action.

#include <QFrame>

class QLabel;
class QVBoxLayout;

class Plate : public QFrame {
    Q_OBJECT
public:
    Plate(const QString &index, const QString &title, QWidget *parent = nullptr);
    explicit Plate(const QString &title, QWidget *parent = nullptr) : Plate(QString(), title, parent) {}
    QVBoxLayout *body() const { return body_; }
    void setStatus(const QString &text);
    void setTitle(const QString &text);
    void setAttention(bool on);  // hazard stripes in the header
    void setAccent(const QColor &) {}  // kept for callers of the previous theme

protected:
    void paintEvent(QPaintEvent *e) override;

private:
    QLabel *index_, *title_, *status_;
    QVBoxLayout *body_;
    bool attention_ = false;
};
