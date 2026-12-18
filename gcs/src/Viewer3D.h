#pragma once
// A CAD viewport for the 3-D model that `python -m swarmnet.design mesh` builds: shaded solids
// with feature edges, x-ray (internals through a ghosted skin), a section plane, part picking and
// visibility, CG / neutral point markers, view presets with smooth camera moves, and an axis
// triad. Model frame: x aft, y right, z up, metres (the aerodynamics' frame).

#include <QElapsedTimer>
#include <QHash>
#include <QJsonObject>
#include <QMatrix4x4>
#include <QOpenGLExtraFunctions>
#include <QOpenGLWidget>
#include <QQuaternion>
#include <QSet>
#include <QVector3D>
#include <QVector>

class QOpenGLShaderProgram;
class QPainter;
class QTimer;
class QVariantAnimation;
class ViewerOverlay;

class Viewer3D : public QOpenGLWidget, protected QOpenGLExtraFunctions {
    Q_OBJECT
public:
    enum class Mode { Shaded, Edges, XRay };
    enum class View { Iso, Top, Front, Side, Fit };

    explicit Viewer3D(QWidget *parent = nullptr);
    ~Viewer3D() override;

    // `mesh --json` output. `keepCamera` keeps the view (a live edit), else frames the model.
    void setMesh(const QJsonObject &mesh, bool keepCamera = false);
    void clear();
    void setMode(Mode m);
    Mode mode() const { return mode_; }
    void setView(View v, bool animate = true);
    void setPartVisible(const QString &name, bool on);
    void setGroupVisible(const QString &group, bool on);
    bool partVisible(const QString &name) const { return !hidden_.contains(name); }
    void select(const QString &name);  // empty: none
    QString selected() const { return selected_; }
    // Section plane: axis 0 x, 1 y, 2 z; `t` 0..1 across the model's bounds. Off when !on.
    void setSection(bool on, int axis = 0, double t = 0.5);
    void setMarkersVisible(bool on);
    // Swing every control surface about its hinge (degrees, trailing edge down positive);
    // ailerons and elevons deflect opposite on the two sides, as for a roll input.
    void setDeflection(double deg);
    bool hasControls() const;
    // Play a flight action: named control surfaces at these angles (same sign convention; they
    // override the slider) and named props / rotors spinning at these throttles (0..1). Parts
    // not named keep the slider and stay still. An empty pair returns to the slider alone.
    void setActuation(const QHash<QString, double> &surfaces, const QHash<QString, double> &throttle);
    bool actuating() const { return !partDefl_.isEmpty() || !throttle_.isEmpty(); }
    QStringList partNames() const;
    // Replay a flight: the whole aircraft turned to this attitude (body to earth, in the flight
    // model's axes: x forward, y right, z down) about `pivot` and lifted `lift` metres above
    // where it rests; the control channels (degrees, the flight model's signs: elevator positive
    // nose down, aileron positive roll right, rudder positive nose left, flap down) move each
    // surface by its role (FlightPose.h), and every prop turns at `throttle`. `hud` shows top left.
    // clearPose returns to the still model.
    void setPose(const QQuaternion &bodyToEarth, const QVector3D &pivot, float lift);
    void setChannels(const QHash<QString, double> &deg, double throttle);
    void setHud(const QString &text);
    void clearPose();
    bool posed() const { return posed_; }

signals:
    void partClicked(const QString &name);  // empty when clicking empty space
    void partHovered(const QString &name);

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent *e) override;
    void mouseMoveEvent(QMouseEvent *e) override;
    void mouseReleaseEvent(QMouseEvent *e) override;
    void mouseDoubleClickEvent(QMouseEvent *e) override;
    void wheelEvent(QWheelEvent *e) override;
    void leaveEvent(QEvent *e) override;
    void resizeEvent(QResizeEvent *e) override;

private:
    struct Part {
        QString name, kind, group;
        QVector<float> tri;    // interleaved position + normal, triangles expanded
        QVector<float> lines;  // feature-edge segments, positions
        QVector<QVector3D> pos;  // for picking
        QVector<unsigned> idx;
        unsigned vbo = 0, ebo = 0, lvbo = 0;
        int lineCount = 0;
        QVector3D lo, hi;
        bool uploaded = false;
        QVector3D hingeA, hingeB;  // control surfaces: the hinge axis
        float sense = 0;           // +1 / -1 for controls, 0 for fixed parts
        QString control;           // controls: the role (aileron, elevator, rudder, flap, elevon)
        QVector3D hub, spinAxis;   // props and rotors: where and about what they turn
        float hand = 0;            // +1 / -1 sense of rotation, 0 for parts that do not spin
        float spin = 0;            // current blade angle, degrees
        QMatrix4x4 model() const;
    };
    struct Camera {
        QVector3D target;
        double yaw = -135, pitch = 24, dist = 2;  // degrees, metres
    };

    void upload();
    void freeBuffers();
    QMatrix4x4 projection() const;
    QMatrix4x4 viewMatrix() const;
    QMatrix4x4 viewMatrix(const Camera &c) const;
    QVector3D eye(const Camera &c) const;
    Camera framed(View v) const;
    void animateTo(const Camera &c);
    QString pick(const QPoint &p) const;
    QColor colorOf(const Part &p) const;
    void drawGrid(const QMatrix4x4 &mvp);
    void drawOverlay(QPainter &p);
    friend class ViewerOverlay;
    QPointF project(const QVector3D &w) const;

    QVector<Part> parts_;
    QJsonObject markers_, stats_;
    QVector3D lo_, hi_;
    QSet<QString> hidden_;
    QString selected_, hovered_;
    Mode mode_ = Mode::Shaded;
    bool section_ = false, markersOn_ = true;
    bool posed_ = false;
    QMatrix4x4 poseM_;                // model frame: about the pivot, then lifted
    QHash<QString, double> channels_;  // replay: control channels, degrees
    QString hud_;
    int sectionAxis_ = 0;
    double sectionT_ = 0.5;
    double deflection_ = 0;
    QHash<QString, double> partDefl_, throttle_;
    QTimer *spinTimer_ = nullptr;
    QElapsedTimer spinClock_;
    Camera cam_;
    QVariantAnimation *anim_ = nullptr;
    ViewerOverlay *overlay_ = nullptr;  // markers, triad, labels: a QPainter layer over the GL
    QPoint last_, pressAt_;
    Qt::MouseButton dragButton_ = Qt::NoButton;
    bool dirty_ = false, glReady_ = false;
    QOpenGLShaderProgram *solid_ = nullptr, *flat_ = nullptr;
    unsigned vao_ = 0, gridVbo_ = 0;
    int gridCount_ = 0;
};
