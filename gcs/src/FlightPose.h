#pragma once
// A six-degree-of-freedom run shown on the 3D model: the flight model's attitude and control
// channels turned into the CAD viewer's frame and hinge signs. Header-only so the unit tests
// check it without a GL context.
//
// Flight model: body x forward, y right, z down; earth north, east, down; elevator positive
// nose down (trailing edge down), aileron positive roll right (right trailing edge up), rudder
// positive nose left (trailing edge left), flap positive down.
// Viewer: model x aft, y right, z up; a hinge's positive deflection is trailing edge down, or
// trailing edge right on a fin; `sense` is -1 on the left of a rolling surface.

#include <QHash>
#include <QQuaternion>
#include <QString>

namespace flightpose {

// Body-to-earth (Z-Y-X Euler: heading, pitch, bank, degrees) as a quaternion.
inline QQuaternion bodyToEarth(double headingDeg, double pitchDeg, double bankDeg) {
    return QQuaternion::fromAxisAndAngle(0, 0, 1, float(headingDeg)) * QQuaternion::fromAxisAndAngle(0, 1, 0, float(pitchDeg)) *
           QQuaternion::fromAxisAndAngle(1, 0, 0, float(bankDeg));
}

// The same rotation in the model frame. Body and earth both map to the model frame by a half
// turn about y, so the rotation keeps its y part and flips its x and z parts.
inline QQuaternion modelFrame(const QQuaternion &q) { return QQuaternion(q.scalar(), -q.x(), q.y(), -q.z()); }

// A surface's viewer deflection, degrees, for its role and side.
inline double surfaceDeflection(const QString &control, float sense, const QHash<QString, double> &ch) {
    const double e = ch.value(QStringLiteral("elevator")), a = ch.value(QStringLiteral("aileron")),
                 r = ch.value(QStringLiteral("rudder")), f = ch.value(QStringLiteral("flap"));
    if (control == QStringLiteral("aileron")) return -sense * a;
    if (control == QStringLiteral("elevon")) return e - sense * a;
    if (control == QStringLiteral("flaperon")) return f - sense * a;
    if (control == QStringLiteral("elevator") || control == QStringLiteral("ruddervator")) return e;
    if (control == QStringLiteral("rudder")) return -r;
    if (control == QStringLiteral("flap")) return f;
    return 0;
}

}  // namespace flightpose
