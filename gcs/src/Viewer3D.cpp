#include "Viewer3D.h"

#include "Theme.h"

#include <QJsonArray>
#include <QMouseEvent>
#include <QOpenGLShaderProgram>
#include <QPainter>
#include <QPainterPath>
#include <QResizeEvent>
#include <QSurfaceFormat>
#include <QVariantAnimation>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <limits>

using namespace theme;

namespace {
const char *kSolidVs = R"(#version 330 core
layout(location = 0) in vec3 pos;
layout(location = 1) in vec3 nrm;
uniform mat4 mvp;
uniform mat4 view;
uniform mat4 model;
uniform vec4 clipPlane;
out vec3 vN;
out vec3 vV;
out vec3 vW;
void main() {
    vec4 w = model * vec4(pos, 1.0);
    vN = mat3(view) * (mat3(model) * nrm);
    vec4 e = view * w;
    vV = -e.xyz;
    vW = w.xyz;
    gl_ClipDistance[0] = dot(w, clipPlane);
    gl_Position = mvp * w;
}
)";
// Studio lighting: a key light from above-front, a cool fill, a sky/ground hemisphere and a
// fresnel rim, so curvature reads clearly on a dark floor. X-ray fades faces seen edge-on less
// than those seen square-on, the usual ghosted-skin look.
const char *kSolidFs = R"(#version 330 core
in vec3 vN;
in vec3 vV;
in vec3 vW;
uniform vec4 color;
uniform float xray;
uniform vec3 sky;
uniform vec3 ground;
out vec4 frag;
void main() {
    vec3 n = normalize(vN);
    vec3 v = normalize(vV);
    if (!gl_FrontFacing) n = -n;
    vec3 key = normalize(vec3(0.35, 0.65, 0.68));
    vec3 fill = normalize(vec3(-0.6, -0.2, 0.4));
    float hemi = 0.5 + 0.5 * n.y;
    vec3 amb = mix(ground, sky, hemi) * 0.32;
    float d = max(dot(n, key), 0.0) * 0.62 + max(dot(n, fill), 0.0) * 0.16;
    vec3 h = normalize(key + v);
    float spec = pow(max(dot(n, h), 0.0), 64.0) * 0.28;
    float rim = pow(1.0 - max(dot(n, v), 0.0), 3.0) * 0.22;
    vec3 c = color.rgb * (amb + d) + vec3(spec) + rim * sky;
    float a = color.a;
    if (xray > 0.5) a = color.a * (0.25 + 0.75 * pow(1.0 - abs(dot(n, v)), 2.0));
    frag = vec4(c, a);
}
)";
const char *kFlatVs = R"(#version 330 core
layout(location = 0) in vec3 pos;
uniform mat4 mvp;
uniform mat4 model;
uniform vec4 clipPlane;
void main() {
    vec4 w = model * vec4(pos, 1.0);
    gl_ClipDistance[0] = dot(w, clipPlane);
    gl_Position = mvp * w;
}
)";
const char *kFlatFs = R"(#version 330 core
uniform vec4 color;
out vec4 frag;
void main() { frag = color; }
)";

QVector3D vec3(const QJsonArray &a) { return {float(a.at(0).toDouble()), float(a.at(1).toDouble()), float(a.at(2).toDouble())}; }

bool rayTriangle(const QVector3D &o, const QVector3D &d, const QVector3D &a, const QVector3D &b, const QVector3D &c,
                 float &t) {
    const QVector3D e1 = b - a, e2 = c - a, p = QVector3D::crossProduct(d, e2);
    const float det = QVector3D::dotProduct(e1, p);
    if (std::abs(det) < 1e-12f) return false;
    const float inv = 1.0f / det;
    const QVector3D s = o - a;
    const float u = QVector3D::dotProduct(s, p) * inv;
    if (u < 0 || u > 1) return false;
    const QVector3D q = QVector3D::crossProduct(s, e1);
    const float v = QVector3D::dotProduct(d, q) * inv;
    if (v < 0 || u + v > 1) return false;
    t = QVector3D::dotProduct(e2, q) * inv;
    return t > 0;
}
}  // namespace

// Painted on top of the GL picture as an ordinary widget, so the text and markers are drawn by
// the raster engine (crisp, and included in grab()), and mouse events pass through to the view.
class ViewerOverlay : public QWidget {
public:
    explicit ViewerOverlay(Viewer3D *v) : QWidget(v), view_(v) {
        setAttribute(Qt::WA_TransparentForMouseEvents);
        setAttribute(Qt::WA_NoSystemBackground);
    }

protected:
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        view_->drawOverlay(p);
    }

private:
    Viewer3D *view_;
};

Viewer3D::Viewer3D(QWidget *parent) : QOpenGLWidget(parent) {
    QSurfaceFormat fmt = format();
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    fmt.setSamples(4);
    fmt.setDepthBufferSize(24);
    setFormat(fmt);
    setMouseTracking(true);
    setMinimumSize(320, 240);
    setFocusPolicy(Qt::StrongFocus);
    anim_ = new QVariantAnimation(this);
    anim_->setDuration(420);
    anim_->setEasingCurve(QEasingCurve::InOutCubic);
    overlay_ = new ViewerOverlay(this);
}

void Viewer3D::resizeEvent(QResizeEvent *e) {
    QOpenGLWidget::resizeEvent(e);
    overlay_->setGeometry(rect());
}

Viewer3D::~Viewer3D() {
    makeCurrent();
    freeBuffers();
    if (glReady_) {
        glDeleteVertexArrays(1, &vao_);
        glDeleteBuffers(1, &gridVbo_);
    }
    delete solid_;
    delete flat_;
    doneCurrent();
}

// ------------------------------------------------------------------------------------- data
void Viewer3D::setMesh(const QJsonObject &mesh, bool keepCamera) {
    makeCurrent();
    freeBuffers();
    doneCurrent();
    parts_.clear();
    const float inf = std::numeric_limits<float>::max();
    lo_ = {inf, inf, inf};
    hi_ = -lo_;
    for (const QJsonValue &pv : mesh.value(QStringLiteral("parts")).toArray()) {
        const QJsonObject o = pv.toObject();
        Part p;
        p.name = o.value(QStringLiteral("name")).toString();
        p.kind = o.value(QStringLiteral("kind")).toString();
        p.group = o.value(QStringLiteral("group")).toString();
        const QJsonArray v = o.value(QStringLiteral("vertices")).toArray();
        const QJsonArray n = o.value(QStringLiteral("normals")).toArray();
        const QJsonArray ix = o.value(QStringLiteral("indices")).toArray();
        p.pos.reserve(v.size() / 3);
        for (qsizetype i = 0; i + 2 < v.size(); i += 3) p.pos.append(QVector3D(float(v[i].toDouble()), float(v[i + 1].toDouble()), float(v[i + 2].toDouble())));
        p.lo = {inf, inf, inf};
        p.hi = -p.lo;
        for (const QVector3D &q : p.pos) {
            for (int k = 0; k < 3; ++k) {
                p.lo[k] = std::min(p.lo[k], q[k]);
                p.hi[k] = std::max(p.hi[k], q[k]);
            }
        }
        p.tri.reserve(ix.size() * 6);
        p.idx.reserve(ix.size());
        for (const QJsonValue &iv : ix) {
            const int i = iv.toInt();
            p.idx.append(unsigned(i));
            const QVector3D &q = p.pos[i];
            p.tri << q.x() << q.y() << q.z() << float(n[3 * i].toDouble()) << float(n[3 * i + 1].toDouble()) << float(n[3 * i + 2].toDouble());
        }
        for (const QJsonValue &ev : o.value(QStringLiteral("edges")).toArray()) {
            const QJsonArray e = ev.toArray();
            for (qsizetype i = 0; i + 5 < e.size(); i += 3)
                for (int k = 0; k < 6; ++k) p.lines << float(e[i + k].toDouble());
        }
        p.lineCount = int(p.lines.size() / 3);
        const QJsonObject meta = o.value(QStringLiteral("meta")).toObject();
        const QJsonArray axis = meta.value(QStringLiteral("hinge_axis")).toArray();
        if (p.kind == QStringLiteral("control") && axis.size() == 2) {
            p.hingeA = vec3(axis[0].toArray());
            p.hingeB = vec3(axis[1].toArray());
            const QString c = meta.value(QStringLiteral("control")).toString();
            const bool roll = c == QStringLiteral("aileron") || c == QStringLiteral("elevon") || c == QStringLiteral("flaperon");
            const bool left = p.name.contains(QStringLiteral("(left)"));
            p.sense = (roll && left) ? -1.f : 1.f;
        }
        for (int k = 0; k < 3; ++k) {
            lo_[k] = std::min(lo_[k], p.lo[k]);
            hi_[k] = std::max(hi_[k], p.hi[k]);
        }
        parts_.append(std::move(p));
    }
    markers_ = mesh.value(QStringLiteral("markers")).toObject();
    stats_ = mesh.value(QStringLiteral("stats")).toObject();
    QSet<QString> names;
    for (const Part &p : parts_) names.insert(p.name);
    hidden_.intersect(names);
    if (!names.contains(selected_)) selected_.clear();
    dirty_ = true;
    if (!keepCamera || parts_.isEmpty()) {
        anim_->stop();
        cam_ = framed(View::Iso);
    }
    update();
}

void Viewer3D::clear() { setMesh(QJsonObject()); }

QStringList Viewer3D::partNames() const {
    QStringList out;
    for (const Part &p : parts_) out << p.name;
    return out;
}

void Viewer3D::setMode(Mode m) {
    mode_ = m;
    update();
}

void Viewer3D::setPartVisible(const QString &name, bool on) {
    if (on) hidden_.remove(name);
    else hidden_.insert(name);
    update();
}

void Viewer3D::setGroupVisible(const QString &group, bool on) {
    for (const Part &p : parts_)
        if (p.group == group) setPartVisible(p.name, on);
}

void Viewer3D::select(const QString &name) {
    selected_ = name;
    update();
}

void Viewer3D::setSection(bool on, int axis, double t) {
    section_ = on;
    sectionAxis_ = std::clamp(axis, 0, 2);
    sectionT_ = std::clamp(t, 0.0, 1.0);
    update();
}

QMatrix4x4 Viewer3D::Part::model() const { return QMatrix4x4(); }

bool Viewer3D::hasControls() const {
    return std::any_of(parts_.begin(), parts_.end(), [](const Part &p) { return p.sense != 0; });
}

void Viewer3D::setDeflection(double deg) {
    deflection_ = deg;
    update();
}

void Viewer3D::setMarkersVisible(bool on) {
    markersOn_ = on;
    update();
}

// ------------------------------------------------------------------------------------- camera
QVector3D Viewer3D::eye(const Camera &c) const {
    const double y = qDegreesToRadians(c.yaw), p = qDegreesToRadians(c.pitch);
    return c.target + QVector3D(float(std::cos(p) * std::cos(y)), float(std::cos(p) * std::sin(y)), float(std::sin(p))) * float(c.dist);
}

QMatrix4x4 Viewer3D::viewMatrix(const Camera &c) const {
    QMatrix4x4 m;
    const bool straightDown = std::abs(c.pitch) > 89.0;
    m.lookAt(eye(c), c.target, straightDown ? QVector3D(-1, 0, 0) : QVector3D(0, 0, 1));
    return m;
}
QMatrix4x4 Viewer3D::viewMatrix() const { return viewMatrix(cam_); }

QMatrix4x4 Viewer3D::projection() const {
    QMatrix4x4 m;
    const double size = std::max<double>(0.1, (hi_ - lo_).length());
    m.perspective(30.0f, float(width()) / float(std::max(1, height())), float(std::max(0.005, cam_.dist - 4 * size)), float(cam_.dist + 4 * size));
    return m;
}

Viewer3D::Camera Viewer3D::framed(View v) const {
    Camera c;
    if (parts_.isEmpty()) return c;
    c.target = (lo_ + hi_) / 2;
    const double r = std::max<double>(0.05, (hi_ - lo_).length() / 2);
    const double aspect = double(std::max(1, width())) / std::max(1, height());
    const double fov = qDegreesToRadians(30.0) / 2;
    c.dist = r / std::sin(std::min(fov, std::atan(std::tan(fov) * aspect))) * 0.78;
    // x aft: the nose points to -x. Iso looks from front-left-above, as a drawing's iso view.
    switch (v) {
    case View::Top: c.yaw = -90; c.pitch = 89.9; break;
    case View::Front: c.yaw = 180; c.pitch = 0; break;
    case View::Side: c.yaw = -90; c.pitch = 0; break;
    case View::Iso:
    case View::Fit: c.yaw = cam_.yaw; c.pitch = cam_.pitch; break;
    }
    if (v == View::Iso) {
        c.yaw = -135;
        c.pitch = 24;
    }
    return c;
}

void Viewer3D::setView(View v, bool animate) {
    const Camera to = framed(v);
    if (animate) animateTo(to);
    else {
        cam_ = to;
        update();
    }
}

void Viewer3D::animateTo(const Camera &to) {
    anim_->stop();
    const Camera from = cam_;
    double dyaw = std::fmod(to.yaw - from.yaw + 540.0, 360.0) - 180.0;  // the short way round
    anim_->disconnect(this);
    anim_->setStartValue(0.0);
    anim_->setEndValue(1.0);
    connect(anim_, &QVariantAnimation::valueChanged, this, [this, from, to, dyaw](const QVariant &val) {
        const float t = float(val.toDouble());
        cam_.target = from.target + (to.target - from.target) * t;
        cam_.yaw = from.yaw + dyaw * t;
        cam_.pitch = from.pitch + (to.pitch - from.pitch) * t;
        cam_.dist = from.dist * std::pow(to.dist / from.dist, double(t));
        update();
    });
    anim_->start();
}

// ------------------------------------------------------------------------------------- GL
void Viewer3D::initializeGL() {
    initializeOpenGLFunctions();
    solid_ = new QOpenGLShaderProgram;
    solid_->addShaderFromSourceCode(QOpenGLShader::Vertex, kSolidVs);
    solid_->addShaderFromSourceCode(QOpenGLShader::Fragment, kSolidFs);
    solid_->link();
    flat_ = new QOpenGLShaderProgram;
    flat_->addShaderFromSourceCode(QOpenGLShader::Vertex, kFlatVs);
    flat_->addShaderFromSourceCode(QOpenGLShader::Fragment, kFlatFs);
    flat_->link();
    glGenVertexArrays(1, &vao_);
    glGenBuffers(1, &gridVbo_);
    glReady_ = true;
    dirty_ = true;
}

void Viewer3D::resizeGL(int, int) {}

void Viewer3D::freeBuffers() {
    if (!glReady_) return;
    for (Part &p : parts_) {
        if (!p.uploaded) continue;
        glDeleteBuffers(1, &p.vbo);
        glDeleteBuffers(1, &p.lvbo);
        p.uploaded = false;
    }
}

void Viewer3D::upload() {
    for (Part &p : parts_) {
        if (p.uploaded) continue;
        glGenBuffers(1, &p.vbo);
        glBindBuffer(GL_ARRAY_BUFFER, p.vbo);
        glBufferData(GL_ARRAY_BUFFER, p.tri.size() * sizeof(float), p.tri.constData(), GL_STATIC_DRAW);
        glGenBuffers(1, &p.lvbo);
        glBindBuffer(GL_ARRAY_BUFFER, p.lvbo);
        glBufferData(GL_ARRAY_BUFFER, p.lines.size() * sizeof(float), p.lines.constData(), GL_STATIC_DRAW);
        p.uploaded = true;
    }
    // floor grid: 10 cm lines under the model, 1 m around it
    QVector<float> g;
    if (!parts_.isEmpty()) {
        const float z = lo_.z() - 0.02f;
        const float step = 0.1f;
        const float x0 = std::floor((lo_.x() - 0.5f) / step) * step, x1 = std::ceil((hi_.x() + 0.5f) / step) * step;
        const float y0 = std::floor((lo_.y() - 0.5f) / step) * step, y1 = std::ceil((hi_.y() + 0.5f) / step) * step;
        for (float x = x0; x <= x1 + 1e-4f; x += step) g << x << y0 << z << x << y1 << z;
        for (float y = y0; y <= y1 + 1e-4f; y += step) g << x0 << y << z << x1 << y << z;
    }
    gridCount_ = int(g.size() / 3);
    glBindBuffer(GL_ARRAY_BUFFER, gridVbo_);
    glBufferData(GL_ARRAY_BUFFER, g.size() * sizeof(float), g.constData(), GL_STATIC_DRAW);
    dirty_ = false;
}

QColor Viewer3D::colorOf(const Part &p) const {
    if (p.group == QStringLiteral("internal")) {
        if (p.kind == QStringLiteral("battery")) return kWarn;
        if (p.kind == QStringLiteral("payload")) return kCyan;
        return kAcid;
    }
    if (p.group == QStringLiteral("propulsion")) {
        if (p.kind == QStringLiteral("motor")) return QColor(0x4A, 0x50, 0x57);
        if (p.kind == QStringLiteral("spinner")) return QColor(0xB9, 0xC0, 0xC6);
        return QColor(0x3A, 0x3F, 0x45);  // blades: dark composite
    }
    if (p.kind == QStringLiteral("control")) return QColor(0xB4, 0xBE, 0xC6);
    if (p.group == QStringLiteral("body")) return QColor(0xA9, 0xB1, 0xB8);
    return QColor(0xC9, 0xCF, 0xD4);
}

void Viewer3D::drawGrid(const QMatrix4x4 &mvp) {
    if (!gridCount_) return;
    flat_->bind();
    flat_->setUniformValue("mvp", mvp);
    flat_->setUniformValue("model", QMatrix4x4());
    flat_->setUniformValue("clipPlane", QVector4D(0, 0, 0, 1));
    flat_->setUniformValue("color", QVector4D(kLine.redF(), kLine.greenF(), kLine.blueF(), 0.55f));
    glBindBuffer(GL_ARRAY_BUFFER, gridVbo_);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
    glDrawArrays(GL_LINES, 0, gridCount_);
}

void Viewer3D::paintGL() {
    const qreal dpr = devicePixelRatioF();
    glViewport(0, 0, int(width() * dpr), int(height() * dpr));
    glClearColor(kVoid.redF(), kVoid.greenF(), kVoid.blueF(), 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (dirty_) upload();
    glBindVertexArray(vao_);
    const QMatrix4x4 view = viewMatrix(), mvp = projection() * view;
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_MULTISAMPLE);
    drawGrid(mvp);

    QVector4D plane(0, 0, 0, 1);  // keeps everything
    if (section_ && !parts_.isEmpty()) {
        const float at = lo_[sectionAxis_] + float(sectionT_) * (hi_[sectionAxis_] - lo_[sectionAxis_]);
        QVector4D n(0, 0, 0, 0);
        n[sectionAxis_] = -1;  // keep the part below the plane's coordinate
        n[3] = at;
        plane = n;
        glEnable(GL_CLIP_DISTANCE0);
    }
    const bool xray = mode_ == Mode::XRay;
    // a control swings about its hinge; the axis's direction is chosen so that positive is
    // trailing edge down (or to the right for a fin), whichever way the hinge points was built
    auto modelOf = [this](const Part &p) {
        QMatrix4x4 m;
        if (p.sense == 0 || deflection_ == 0) return m;
        QVector3D axis = (p.hingeB - p.hingeA).normalized();
        const QVector3D aft(1, 0, 0);
        // rotating about +axis by +angle moves an aft point by axis x aft: make that point down
        // (-z) for a horizontal surface, or +y for a vertical one
        const QVector3D move = QVector3D::crossProduct(axis, aft);
        const bool vertical = std::abs(axis.z()) > std::abs(axis.y());
        if ((vertical ? move.y() : -move.z()) < 0) axis = -axis;
        m.translate(p.hingeA);
        m.rotate(float(deflection_ * p.sense), axis);
        m.translate(-p.hingeA);
        return m;
    };
    auto drawParts = [&](bool internalPass, bool ghost) {
        solid_->bind();
        solid_->setUniformValue("mvp", mvp);
        solid_->setUniformValue("view", view);
        solid_->setUniformValue("clipPlane", plane);
        solid_->setUniformValue("sky", QVector3D(0.80f, 0.86f, 0.92f));
        solid_->setUniformValue("ground", QVector3D(0.22f, 0.23f, 0.25f));
        solid_->setUniformValue("xray", ghost ? 1.0f : 0.0f);
        for (const Part &p : parts_) {
            if (hidden_.contains(p.name)) continue;
            const bool internal = p.group == QStringLiteral("internal");
            if (internal != internalPass) continue;
            QColor c = colorOf(p);
            float a = 1.0f;
            if (ghost) a = 0.42f;
            if (p.name == selected_) c = kAcid;
            else if (p.name == hovered_) c = c.lighter(118);
            solid_->setUniformValue("color", QVector4D(c.redF(), c.greenF(), c.blueF(), a));
            solid_->setUniformValue("model", modelOf(p));
            glBindBuffer(GL_ARRAY_BUFFER, p.vbo);
            glEnableVertexAttribArray(0);
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), nullptr);
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<void *>(3 * sizeof(float)));
            glDrawArrays(GL_TRIANGLES, 0, int(p.tri.size() / 6));
        }
        glDisableVertexAttribArray(1);
    };
    // internals first and opaque; in shaded mode they are hidden inside the skin anyway
    if (xray) {
        drawParts(true, false);
        glDepthMask(GL_FALSE);
        drawParts(false, true);
        glDepthMask(GL_TRUE);
    } else {
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1.0f, 1.0f);
        drawParts(true, false);
        drawParts(false, false);
        glDisable(GL_POLYGON_OFFSET_FILL);
    }
    if (mode_ != Mode::Shaded || !selected_.isEmpty()) {
        flat_->bind();
        flat_->setUniformValue("mvp", mvp);
        flat_->setUniformValue("clipPlane", plane);
        for (const Part &p : parts_) {
            if (hidden_.contains(p.name) || !p.lineCount) continue;
            if (mode_ == Mode::Shaded && p.name != selected_) continue;
            const QColor c = p.name == selected_ ? kAcid : (xray ? kDim : QColor(0x2A, 0x2F, 0x34));
            flat_->setUniformValue("color", QVector4D(c.redF(), c.greenF(), c.blueF(), 1.0f));
            flat_->setUniformValue("model", modelOf(p));
            glBindBuffer(GL_ARRAY_BUFFER, p.lvbo);
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
            glDrawArrays(GL_LINES, 0, p.lineCount);
        }
    }
    glDisable(GL_CLIP_DISTANCE0);
    glDisableVertexAttribArray(0);
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glUseProgram(0);
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    overlay_->update();
}

QPointF Viewer3D::project(const QVector3D &w) const {
    const QVector4D c = projection() * viewMatrix() * QVector4D(w, 1.0f);
    if (c.w() <= 0) return {-1e6, -1e6};
    return {(c.x() / c.w() * 0.5 + 0.5) * width(), (1 - (c.y() / c.w() * 0.5 + 0.5)) * height()};
}

void Viewer3D::drawOverlay(QPainter &p) {
    if (parts_.isEmpty()) {
        p.setPen(kDim);
        p.setFont(ui(11));
        p.drawText(rect(), Qt::AlignCenter, tr("Pick a model to see it in 3D"));
        return;
    }
    // CG (quartered disc, as on drawings) and neutral point (triangle)
    if (markersOn_) {
        auto at = [&](const char *key) -> std::optional<QVector3D> {
            const QJsonArray a = markers_.value(QLatin1String(key)).toArray();
            if (a.size() < 3) return std::nullopt;
            return vec3(a);
        };
        if (auto cg = at("cg")) {
            const QPointF s = project(*cg);
            const double r = 7;
            p.setPen(QPen(kVoid, 1.5));
            p.setBrush(kBone);
            p.drawEllipse(s, r, r);
            p.setBrush(kVoid);
            p.setPen(Qt::NoPen);
            p.drawPie(QRectF(s.x() - r, s.y() - r, 2 * r, 2 * r), 0, 90 * 16);
            p.drawPie(QRectF(s.x() - r, s.y() - r, 2 * r, 2 * r), 180 * 16, 90 * 16);
            p.setPen(kBone);
            p.setFont(ui(9, 600));
            p.drawText(s + QPointF(r + 5, -r), QStringLiteral("CG"));
        }
        if (auto np = at("np")) {
            const QPointF s = project(*np);
            QPainterPath tri;
            tri.moveTo(s + QPointF(0, -7));
            tri.lineTo(s + QPointF(6.5, 5));
            tri.lineTo(s + QPointF(-6.5, 5));
            tri.closeSubpath();
            p.setPen(QPen(kVoid, 1.5));
            p.setBrush(kCyan);
            p.drawPath(tri);
            p.setPen(kCyan);
            p.setFont(ui(9, 600));
            p.drawText(s + QPointF(10, 12), QStringLiteral("NP"));
        }
    }
    // axis triad, bottom left: x aft (signal), y right (mint), z up (cyan)
    const QPointF o(46, height() - 46);
    const QMatrix4x4 v = viewMatrix();
    const struct { QVector3D d; QColor c; const char *t; } axes[] = {
        {{1, 0, 0}, kSignal, "X"}, {{0, 1, 0}, kAcid, "Y"}, {{0, 0, 1}, kCyan, "Z"}};
    for (const auto &a : axes) {
        const QVector3D s = v.mapVector(a.d);
        const QPointF e = o + QPointF(s.x(), -s.y()) * 28;
        p.setPen(QPen(a.c, 2, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(o, e);
        p.setFont(ui(8.5, 600));
        p.drawText(e + QPointF(s.x() * 8 - 4, -s.y() * 8 + 4), QLatin1String(a.t));
    }
    // overall size, bottom right
    const QJsonArray dims = stats_.value(QStringLiteral("overall_m")).toArray();
    if (dims.size() == 3) {
        const QString t = tr("%1 L  ×  %2 SPAN  ×  %3 H   mm")
                              .arg(dims[0].toDouble() * 1000, 0, 'f', 0)
                              .arg(dims[1].toDouble() * 1000, 0, 'f', 0)
                              .arg(dims[2].toDouble() * 1000, 0, 'f', 0);
        p.setFont(ui(9.5));
        p.setPen(kDim);
        p.drawText(QRectF(0, height() - 30, width() - 16, 20), Qt::AlignRight | Qt::AlignVCenter, t);
    }
    if (!hovered_.isEmpty()) {
        p.setFont(ui(10, 500));
        const QString t = hovered_;
        const QRectF box(last_ + QPointF(14, 10), QSizeF(p.fontMetrics().horizontalAdvance(t) + 16, 22));
        p.setPen(Qt::NoPen);
        p.setBrush(alpha(kPanelRaised, 235));
        p.drawRoundedRect(box, 6, 6);
        p.setPen(kBone);
        p.drawText(box, Qt::AlignCenter, t);
    }
}

// ------------------------------------------------------------------------------------- picking
QString Viewer3D::pick(const QPoint &pt) const {
    if (parts_.isEmpty()) return {};
    const QMatrix4x4 inv = (projection() * viewMatrix()).inverted();
    const double nx = 2.0 * pt.x() / width() - 1, ny = 1 - 2.0 * pt.y() / height();
    const QVector4D a = inv * QVector4D(float(nx), float(ny), -1, 1), b = inv * QVector4D(float(nx), float(ny), 1, 1);
    const QVector3D o = a.toVector3DAffine(), d = (b.toVector3DAffine() - o).normalized();
    float best = std::numeric_limits<float>::max();
    QString hit;
    const bool xray = mode_ == Mode::XRay;
    for (const Part &p : parts_) {
        if (hidden_.contains(p.name)) continue;
        if (xray && p.group != QStringLiteral("internal")) continue;  // x-ray: pick what you look at
        for (qsizetype i = 0; i + 2 < p.idx.size(); i += 3) {
            float t;
            if (rayTriangle(o, d, p.pos[p.idx[i]], p.pos[p.idx[i + 1]], p.pos[p.idx[i + 2]], t) && t < best) {
                if (section_) {
                    const QVector3D hitP = o + d * t;
                    const float at = lo_[sectionAxis_] + float(sectionT_) * (hi_[sectionAxis_] - lo_[sectionAxis_]);
                    if (hitP[sectionAxis_] > at) continue;
                }
                best = t;
                hit = p.name;
            }
        }
    }
    return hit;
}

// ------------------------------------------------------------------------------------- input
void Viewer3D::mousePressEvent(QMouseEvent *e) {
    anim_->stop();
    last_ = pressAt_ = e->pos();
    dragButton_ = e->button();
}

void Viewer3D::mouseMoveEvent(QMouseEvent *e) {
    const QPoint d = e->pos() - last_;
    last_ = e->pos();
    if (dragButton_ == Qt::NoButton) {
        const QString h = pick(e->pos());
        if (h != hovered_) {
            hovered_ = h;
            emit partHovered(h);
        }
        update();
        return;
    }
    const bool pan = dragButton_ == Qt::RightButton || dragButton_ == Qt::MiddleButton || (e->modifiers() & Qt::ShiftModifier);
    if (pan) {
        const QMatrix4x4 v = viewMatrix();
        const QVector3D right(v(0, 0), v(0, 1), v(0, 2)), up(v(1, 0), v(1, 1), v(1, 2));
        const double k = 2 * cam_.dist * std::tan(qDegreesToRadians(15.0)) / std::max(1, height());
        cam_.target += (-right * float(d.x()) + up * float(d.y())) * float(k);
    } else {
        cam_.yaw -= d.x() * 0.35;
        cam_.pitch = std::clamp(cam_.pitch + d.y() * 0.35, -89.9, 89.9);
    }
    update();
}

void Viewer3D::mouseReleaseEvent(QMouseEvent *e) {
    if ((e->pos() - pressAt_).manhattanLength() < 4 && dragButton_ == Qt::LeftButton) {
        selected_ = pick(e->pos());
        emit partClicked(selected_);
        update();
    }
    dragButton_ = Qt::NoButton;
}

void Viewer3D::mouseDoubleClickEvent(QMouseEvent *e) {
    // focus the camera on the part under the cursor
    const QString name = pick(e->pos());
    for (const Part &p : parts_) {
        if (p.name != name) continue;
        Camera c = cam_;
        c.target = (p.lo + p.hi) / 2;
        c.dist = std::max(0.08, double((p.hi - p.lo).length()) * 1.6);
        animateTo(c);
        return;
    }
    setView(View::Fit);
}

void Viewer3D::wheelEvent(QWheelEvent *e) {
    anim_->stop();
    const double steps = e->angleDelta().y() / 120.0;
    const double f = std::pow(0.87, steps);
    // zoom toward the cursor: move the target along the cursor ray by the same fraction
    const QMatrix4x4 inv = (projection() * viewMatrix()).inverted();
    const QPointF pt = e->position();
    const double nx = 2.0 * pt.x() / width() - 1, ny = 1 - 2.0 * pt.y() / height();
    const QVector3D a = (inv * QVector4D(float(nx), float(ny), -1, 1)).toVector3DAffine();
    const QVector3D b = (inv * QVector4D(float(nx), float(ny), 1, 1)).toVector3DAffine();
    const QVector3D dir = (b - a).normalized();
    const QVector3D e0 = eye(cam_);
    const float along = QVector3D::dotProduct(cam_.target - e0, dir);
    const QVector3D aim = e0 + dir * along;
    cam_.target += (aim - cam_.target) * float(1 - f);
    cam_.dist = std::clamp(cam_.dist * f, 0.02, 200.0);
    update();
}

void Viewer3D::leaveEvent(QEvent *) {
    hovered_.clear();
    update();
}
