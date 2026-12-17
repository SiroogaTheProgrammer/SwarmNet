#pragma once
// The airfoil bench: open an airfoil coordinate file (.dat, e.g. from airfoiltools.com), see
// the profile split into its top and bottom halves, set a scale (a 200 mm chord: 200) and
// write <name>_top.txt and <name>_bottom.txt for SolidWorks "Curve Through XYZ Points".
// `python -m swarmnet.design dat` does the reading, splitting and writing; the bench shows it.

#include <QJsonObject>
#include <QPolygonF>
#include <QWidget>

class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QTextBrowser;

// The profile drawn to scale (equal axes): top in blue, bottom in green, the chord line dashed.
class AirfoilView : public QWidget {
    Q_OBJECT
public:
    explicit AirfoilView(QWidget *parent = nullptr);
    void setProfile(const QPolygonF &top, const QPolygonF &bottom, const QString &label);
    void clear();

protected:
    void paintEvent(QPaintEvent *e) override;

private:
    QPolygonF top_, bottom_;
    QString label_;
};

class AirfoilBench : public QWidget {
    Q_OBJECT
public:
    explicit AirfoilBench(QWidget *parent = nullptr);
    // scale 0 and an empty outDir keep the current ones
    void openFile(const QString &path, double scale = 0, const QString &outDir = QString());

private:
    void chooseFile();
    void chooseFolder();
    void preview();  // read and split, write nothing
    void exportCurves();
    void run(bool write);
    void showResult(const QJsonObject &d);

    QString path_;
    int request_ = 0;
    QPushButton *openBtn_;
    QLabel *file_;
    QDoubleSpinBox *scale_;
    QLineEdit *outDir_;
    QPushButton *browseBtn_;
    QPushButton *exportBtn_;
    QLabel *status_;
    AirfoilView *view_;
    QTextBrowser *info_;
};
