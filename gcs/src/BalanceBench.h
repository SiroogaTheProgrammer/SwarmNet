#pragma once
// The balance bench: open a model (fleet, an uploaded .toml, or a design), see its side
// silhouette with every mass item, drag the removable ones along x and watch the centre of
// gravity move against the neutral point and the safe range; apply the exact fixes
// (`python -m swarmnet.design balance` solves them; the bench redoes the same first-moment
// arithmetic live while you drag).

#include <QJsonObject>
#include <QPixmap>
#include <QVector>
#include <QWidget>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QTextBrowser;
class QVBoxLayout;

struct BalanceItem {
    QString name;
    double kg = 0, x = 0, x0 = 0, z = 0;
    bool movable = false;  // battery, payload and avionics; the airframe's own masses stay put
    bool battery = false;
    bool ballast = false;  // added on the bench by a fix
    bool hasZ = false;     // placed at its internal box's height, else on the datum line
};

struct BalanceState {
    QVector<BalanceItem> items;
    double xNp = 0, mac = 0.1, macX = 0, lo = 0, hi = 0, rootLe = 0, target = 0.10;
    double noseX = 0, tailX = 0;
    bool aero = true;           // false for an uploaded mesh: no neutral point, no safe range
    double cgY = 0, cgZ = 0;    // mesh mode: the full 3D centre of gravity
    QJsonObject meshInfo;       // mesh mode: the engine's whole answer
    double mass() const;
    double cg() const;
    double margin() const { return (xNp - cg()) / mac; }
    double targetX() const { return xNp - target * mac; }
    QString status() const;
};

class BalanceView;

class BalanceBench : public QWidget {
    Q_OBJECT
public:
    explicit BalanceBench(QWidget *parent = nullptr);
    void setModels(const QStringList &codes);
    void open(const QString &code);
    void openText(const QString &toml, const QString &label);

private:
    void load(const QStringList &args, const QByteArray &stdinText, const QString &label);
    void setBalance(const QJsonObject &b);
    void setMesh(const QJsonObject &m);
    void update();  // numbers, fixes and the table from state_
    void uploadFile();
    void loadMesh(const QString &path);

    QComboBox *model_;
    QPushButton *upload_, *reset_, *applyMove_, *applyBallast_;
    QDoubleSpinBox *target_;
    QLabel *title_, *status_, *movesHint_;
    QTextBrowser *numbers_, *drops_;
    BalanceView *view_;
    BalanceState state_;
    QJsonObject mesh_;
    QString code_;
    int request_ = 0;
    bool loading_ = false;
};
