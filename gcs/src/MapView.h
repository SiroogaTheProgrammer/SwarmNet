#pragma once
// The operational picture: sectors, terrain zones, drones, radio links and fused estimates.
// "Ground" mode draws only what reached the ground station; "Truth" mode (simulation only) adds
// true positions, threats and intruders. Wheel zooms, left-drag pans, click selects a drone,
// right-click picks a point (for "investigate").

#include <QJsonArray>
#include <QJsonObject>
#include <QPointF>
#include <QWidget>

class MapView : public QWidget {
    Q_OBJECT
public:
    explicit MapView(QWidget *parent = nullptr);

    void setStatic(const QJsonObject &meta, const QJsonObject &stat);
    void setFrame(const QJsonObject &frame);
    void setTruth(bool on) { truth_ = on; update(); }
    void setSelected(int id) { selected_ = id; update(); }
    void setPicked(const QPointF &p) { picked_ = p; hasPicked_ = true; update(); }

signals:
    void droneClicked(int id);
    void pointPicked(QPointF world);

protected:
    void paintEvent(QPaintEvent *) override;
    void wheelEvent(QWheelEvent *e) override;
    void mousePressEvent(QMouseEvent *e) override;
    void mouseMoveEvent(QMouseEvent *e) override;
    void mouseReleaseEvent(QMouseEvent *e) override;
    void mouseDoubleClickEvent(QMouseEvent *) override { fit(); }
    void resizeEvent(QResizeEvent *) override;

private:
    QPointF toScreen(double x, double y) const;
    QPointF toWorld(const QPointF &s) const;
    void fit();
    QPointF dronePos(const QJsonObject &d) const;

    QJsonObject meta_, static_, frame_;
    bool truth_ = false;
    int selected_ = -1;
    QPointF picked_;
    bool hasPicked_ = false;
    double scale_ = 0.3;  // pixels per metre
    QPointF offset_;      // screen position of world (0, 0)
    QPointF dragFrom_;
    bool dragging_ = false, moved_ = false, fitted_ = false;
};
