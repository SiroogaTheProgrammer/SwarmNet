#pragma once
// A "plate": the minimalist liquid-glass card of the theme. Smooth rounded corners, translucent
// frosted backdrop sampling the ambient liquid (or map), subtle specular rim illumination, a
// calm header with an optional pill index tag, title, and status pill that lights up in mint
// while the plate needs the operator's attention.

#include <QFrame>

class QEnterEvent;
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
    void setAttention(bool on);  // luminous mint pill badge + edge glow in the header
    void setAccent(const QColor &) {}  // kept for callers of the previous theme

protected:
    void paintEvent(QPaintEvent *e) override;
    void enterEvent(QEnterEvent *e) override;
    void leaveEvent(QEvent *e) override;

private:
    QLabel *index_, *title_, *status_;
    QVBoxLayout *body_;
    bool attention_ = false;
    bool hovered_ = false;
};
