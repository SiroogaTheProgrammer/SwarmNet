#pragma once
// Satellite imagery for the map: Esri World Imagery tiles (Web Mercator, 256 px), fetched on
// demand and cached on disk. The simulated world is in local metres, so it is pinned to a real
// place: the operating area's centre sits at (lat, lon), set by the operator. Over real hardware
// that is the real place; in the simulator the photo is a backdrop and its features (a lake, a
// wood) do not line up with the simulated ones - the "sim terrain" layer does.

#include <QHash>
#include <QImage>
#include <QNetworkAccessManager>
#include <QObject>
#include <QPointF>
#include <QSet>

class SatelliteTiles : public QObject {
    Q_OBJECT
public:
    explicit SatelliteTiles(QObject *parent = nullptr);

    void setAnchor(double lat, double lon) { lat0_ = lat, lon0_ = lon; }
    double lat() const { return lat0_; }
    double lon() const { return lon0_; }

    // Local metres (relative to the anchored world point) <-> latitude/longitude.
    QPointF toLatLon(double dx, double dy) const;  // (lat, lon)
    QPointF toLocal(double lat, double lon) const;  // (dx, dy) metres east/north of the anchor

    // The tile, or a null image while it loads (finished loads emit tileReady).
    QImage tile(int z, int x, int y);
    static QString attribution();

signals:
    void tileReady();

private:
    QNetworkAccessManager net_;
    QHash<QString, QImage> cache_;
    QSet<QString> pending_, failed_;
    double lat0_ = 47.397971, lon0_ = 8.546164;  // PX4 SITL's default home
};
