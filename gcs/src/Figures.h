#pragma once
// Small painted figures for the workspace, in the app's theme: a line chart, a top view of an
// aircraft's lifting surfaces (with the vortex-lattice panels coloured by how close each strip
// is to stalling), and a vertical timeline (logbooks, design history).

#include <QColor>
#include <QJsonArray>
#include <QJsonObject>
#include <QList>
#include <QPointF>
#include <QString>
#include <QWidget>

class ChartView : public QWidget {
    Q_OBJECT
public:
    explicit ChartView(QWidget *parent = nullptr);
    void setLabels(const QString &title, const QString &xLabel, const QString &yLabel);
    void clear();
    void addSeries(const QString &name, const QList<QPointF> &points, const QColor &color);
    void addMarker(double x, const QString &label, const QColor &color);  // a dashed vertical line
    QSize sizeHint() const override { return {360, 220}; }

protected:
    void paintEvent(QPaintEvent *) override;

private:
    struct Series { QString name; QList<QPointF> pts; QColor color; };
    struct Marker { double x; QString label; QColor color; };
    QString title_, xLabel_, yLabel_;
    QList<Series> series_;
    QList<Marker> markers_;
};

// The four aerodynamics charts from an `analyse --json` report (any of them may be null).
void fillAeroCharts(const QJsonObject &report, ChartView *power, ChartView *ld, ChartView *lift, ChartView *span);

class PlanformView : public QWidget {
    Q_OBJECT
public:
    explicit PlanformView(QWidget *parent = nullptr);
    // surfaces: `show --json` surfaces; cg: x of the centre of gravity
    void setModel(const QJsonArray &surfaces, double cgX);
    // report: `analyse --json` (panels, spanwise loading, neutral point); empty to clear
    void setReport(const QJsonObject &report);
    void setEmptyText(const QString &text);
    QSize sizeHint() const override { return {420, 320}; }

protected:
    void paintEvent(QPaintEvent *) override;

private:
    QJsonArray surfaces_;
    QJsonObject report_;
    QString emptyText_;
    double cgX_ = 0;
};

class TimelineView : public QWidget {
    Q_OBJECT
public:
    struct Entry {
        QString date, kind, title;
        QStringList lines;
        QColor color;
    };
    explicit TimelineView(QWidget *parent = nullptr);
    void setEntries(const QList<Entry> &entries, const QString &emptyText);
    QSize sizeHint() const override;
    QSize minimumSizeHint() const override { return {300, 80}; }

protected:
    void paintEvent(QPaintEvent *) override;
    void resizeEvent(QResizeEvent *) override { updateGeometry(); }

private:
    int entryHeight(const Entry &e) const;
    QList<Entry> entries_;
    QString empty_;
};
