#pragma once
// The tactical display. Layers, bottom to top: imagery (none, the simulator's own terrain, or
// satellite tiles), a sparse dot grid, terrain hatching, the ground station's radio range, threats
// and fused estimates, radio links, drones. "Ground picture" shows only what reached the ground
// station; "Simulation truth" adds true positions, threats and intruders.
//
// Mouse: wheel zooms, drag pans, click selects a drone, Ctrl/Shift+click adds or removes one,
// Shift+drag box-selects, right-click picks a point, double-click fits. With the ruler on, clicks
// measure distance and bearing. Esc clears the selection and the ruler.
// The buttons at the top right: zoom in/out, fit, ruler, layers.

#include <QImage>
#include <QJsonArray>
#include <QJsonObject>
#include <QPointF>
#include <QRectF>
#include <QSet>
#include <QTimer>
#include <QWidget>

class SatelliteTiles;
class QToolButton;
class QAction;

class MapView : public QWidget {
    Q_OBJECT
public:
    enum class Imagery { None, SimTerrain, Satellite };

    explicit MapView(QWidget *parent = nullptr);

    void setStatic(const QJsonObject &meta, const QJsonObject &stat);
    void setFrame(const QJsonObject &frame);
    void setTruth(bool on) { truth_ = on; update(); }
    void setSweep(bool on);
    void setSelection(const QSet<int> &ids) { selected_ = ids; update(); }
    void setPicked(const QPointF &p) { picked_ = p; hasPicked_ = true; update(); }
    // The simulator's terrain: greyscale, north up, bottom-left corner at world `origin`.
    void setSimTerrain(const QImage &img, QPointF origin, double resM);
    void setImagery(Imagery mode);
    Imagery imagery() const { return imagery_; }
    bool hasSimTerrain() const { return !simTerrain_.isNull(); }
    SatelliteTiles *satellite() const { return sat_; }

signals:
    void selectionChanged(QSet<int> ids);
    void pointPicked(QPointF world);
    void imageryChanged(MapView::Imagery mode);
    void satelliteLocationRequested();

protected:
    void paintEvent(QPaintEvent *) override;
    void wheelEvent(QWheelEvent *e) override;
    void mousePressEvent(QMouseEvent *e) override;
    void mouseMoveEvent(QMouseEvent *e) override;
    void mouseReleaseEvent(QMouseEvent *e) override;
    void mouseDoubleClickEvent(QMouseEvent *) override {
        userView_ = false;
        fit();
    }
    void keyPressEvent(QKeyEvent *e) override;
    void leaveEvent(QEvent *) override { hasCursor_ = false; update(); }
    void resizeEvent(QResizeEvent *) override;

private:
    QPointF toScreen(double x, double y) const;
    QPointF toWorld(const QPointF &s) const;
    void fit();
    void zoomBy(double factor);
    QPointF dronePos(const QJsonObject &d) const;
    QPointF areaCentre() const;
    void drawImagery(class QPainter &p);
    void drawSatellite(class QPainter &p);
    void drawGraticule(class QPainter &p);
    void drawRuler(class QPainter &p);
    void drawInstruments(class QPainter &p);
    void drawCallout(class QPainter &p, const QPointF &at, const QJsonObject &d);
    void buildControls();
    int droneAt(const QPointF &screen) const;

    QJsonObject meta_, static_, frame_;
    bool truth_ = false, sweepOn_ = true;
    bool showLinks_ = true, showEstimates_ = true, showGrid_ = true;
    QSet<int> selected_;
    QPointF picked_, cursor_;
    bool hasPicked_ = false, hasCursor_ = false;
    double scale_ = 0.3;  // pixels per metre
    QPointF offset_;      // screen position of world (0, 0)
    QPointF dragFrom_, boxFrom_;
    bool dragging_ = false, moved_ = false, fitted_ = false, boxing_ = false;
    bool userView_ = false;  // the operator panned or zoomed: stop refitting on resize
    double sweepAngle_ = 0.0;
    QTimer sweepTimer_;

    Imagery imagery_ = Imagery::None;
    QImage simTerrain_;
    QRectF simTerrainWorld_;  // world rectangle the terrain image covers
    SatelliteTiles *sat_ = nullptr;

    bool rulerOn_ = false;
    int rulerPoints_ = 0;  // 0: none, 1: start placed (end follows the cursor), 2: fixed
    QPointF rulerA_, rulerB_;
    QToolButton *rulerBtn_ = nullptr;
    QWidget *controls_ = nullptr;
    QAction *imageryActs_[3] = {nullptr, nullptr, nullptr};
};
