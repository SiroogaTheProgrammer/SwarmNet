#pragma once
// DESIGN: your drone models (designs, one file per revision) and units (physical aircraft with a
// logbook), their aerodynamics and their history. Everything is computed by
// `python -m swarmnet.design` (the same code the simulator and tests use); files live in fleet/.

#include <QJsonObject>
#include <QWidget>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPushButton;
class QTabWidget;
class QTextBrowser;
class ChartView;
class PlanformView;
class TimelineView;

class DesignArea : public QWidget {
    Q_OBJECT
public:
    explicit DesignArea(QWidget *parent = nullptr);
    void refresh();  // re-read fleet/
    void showTab(int index);
    void analyseModel(const QString &codename, int revision = 0);
    int modelCount() const;
    int unitCount() const;

signals:
    void editFile(const QString &path);  // open a fleet file in the code editor
    void fleetChanged(int models, int units);

private:
    QWidget *buildModels();
    QWidget *buildUnits();
    QWidget *buildAero();
    QWidget *buildHistory();
    void showModel(const QString &codename, int revision = 0);
    void showUnit(const QString &tail);
    void showHistory(const QString &codename);
    void runAnalysis();
    void fillAeroRevisions(const QString &codename);
    void newModel();
    void newRevision();
    void newUnit();
    void addLogEntry();
    QString fleetDir() const;
    QJsonObject unitJson(const QString &tail) const;

    QJsonObject list_;  // `list --json`
    QJsonObject shownModel_;
    QTabWidget *tabs_;
    // models
    QListWidget *models_;
    QComboBox *modelRev_;
    QLabel *modelHead_;
    PlanformView *planform_;
    QTextBrowser *modelInfo_;
    // units
    QListWidget *units_;
    QLabel *unitHead_;
    TimelineView *logbook_;
    // aero
    QComboBox *aeroModel_, *aeroRev_;
    QDoubleSpinBox *aeroAlt_;
    QPushButton *analyseBtn_;
    QLabel *aeroStatus_;
    PlanformView *aeroPlan_;
    QTextBrowser *aeroNumbers_;
    ChartView *powerChart_, *ldChart_, *liftChart_, *spanChart_;
    // history
    QComboBox *historyModel_;
    TimelineView *history_;
    int historyRequest_ = 0;
    QString pendingAnalyse_;  // asked for before the fleet list arrived
};
