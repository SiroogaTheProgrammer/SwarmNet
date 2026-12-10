#pragma once
// A "plate": the panel of the theme. Rounded frame with a cut top-right corner, a header with an
// optional index tag (mint outline) and the title in caps, a status at the right that turns into a
// filled mint badge, with a mint edge bar, while the plate needs the operator's action.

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
    void setAttention(bool on);  // mint badge + edge bar in the header
    void setAccent(const QColor &) {}  // kept for callers of the previous theme

protected:
    void paintEvent(QPaintEvent *e) override;

private:
    QLabel *index_, *title_, *status_;
    QVBoxLayout *body_;
    bool attention_ = false;
};
