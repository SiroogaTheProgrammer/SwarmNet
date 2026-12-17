#pragma once
// DESIGN: your drone models (designs, one file per revision) and units (physical aircraft with a
// logbook), their aerodynamics, mission-driven synthesis and their history. Everything is computed
// by `python -m swarmnet.design` (the same code the simulator and tests use); files live in fleet/.

#include <QByteArray>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonObject>
#include <QStringList>
#include <QTimer>
#include <QWidget>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QProcess;
class QProgressBar;
class QPushButton;
class QSpinBox;
class QTabWidget;
class QTableWidget;
class QTextBrowser;
class ChartView;
class CadStudio;
class AirfoilBench;
class BalanceBench;
class ElectronicsBench;
class PlanformView;
class Plate;
class TimelineView;

class DesignArea : public QWidget {
    Q_OBJECT
public:
    explicit DesignArea(QWidget *parent = nullptr);
    ~DesignArea() override;
    void refresh();  // re-read fleet/
    void showTab(int index);
    void analyseModel(const QString &codename, int revision = 0);
    void runSynthArgs(const QString &cliArgs);
    int modelCount() const;
    int unitCount() const;
    // DESIGN → 3D · CAD on a fleet model (the `--cad CODE` start option and "open in 3D").
    void openCad(const QString &codename, int revision = 0);
    void openBalance(const QString &codename);
    void openAirfoil(const QString &path, double scale = 0, const QString &outDir = QString());  // Design → Airfoils, a .dat file to split for SolidWorks
    void openElectronics(const QString &codename);

signals:
    void editFile(const QString &path);  // open a fleet file in the code editor
    void fleetChanged(int models, int units);

private:
    QWidget *buildModels();
    QWidget *buildUnits();
    QWidget *buildAero();
    QWidget *buildHistory();
    QWidget *buildSynth();
    void showModel(const QString &codename, int revision = 0);
    void showUnit(const QString &tail);
    void showHistory(const QString &codename);
    void runAnalysis();
    void fillAeroRevisions(const QString &codename);
    void runSynth();
    void startSynthProcess(const QStringList &args, const QString &label);
    void stopSynth();
    void updateSynthElapsed();
    void handleSynthStderr();
    void showSynthResults(const QJsonObject &root);
    void showSynthDetail(int row);
    void writeSynthesized();
    void newModel();
    void newRevision();
    void newUnit();
    void addLogEntry();
    QString fleetDir() const;
    QJsonObject unitJson(const QString &tail) const;

    QJsonObject list_;  // `list --json`
    QJsonObject shownModel_;
    QTabWidget *tabs_;
    CadStudio *cad_ = nullptr;
    int cadTab_ = -1;
    BalanceBench *balance_ = nullptr;
    int balanceTab_ = -1;
    ElectronicsBench *electronics_ = nullptr;
    int electronicsTab_ = -1;
    AirfoilBench *airfoils_ = nullptr;
    int airfoilTab_ = -1;
    QPushButton *synthCadBtn_ = nullptr;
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
    // synthesize
    QComboBox *synthFamily_ = nullptr;
    QComboBox *synthObjective_ = nullptr;
    QComboBox *synthMaterial_ = nullptr;
    QDoubleSpinBox *synthPayload_ = nullptr;
    QDoubleSpinBox *synthEndurance_ = nullptr;
    QDoubleSpinBox *synthRange_ = nullptr;
    QDoubleSpinBox *synthStall_ = nullptr;
    QDoubleSpinBox *synthCruise_ = nullptr;
    QDoubleSpinBox *synthMinSpan_ = nullptr;
    QDoubleSpinBox *synthMaxSpan_ = nullptr;
    QDoubleSpinBox *synthMaxMass_ = nullptr;
    QDoubleSpinBox *synthAlt_ = nullptr;
    QSpinBox *synthStarts_ = nullptr;
    QPushButton *synthRunBtn_ = nullptr;
    QPushButton *synthStopBtn_ = nullptr;
    QProgressBar *synthProgress_ = nullptr;
    QLabel *synthMeta_ = nullptr;
    QLabel *synthStatus_ = nullptr;
    Plate *synthPlate_ = nullptr;
    QLabel *synthHead_ = nullptr;
    QLineEdit *synthCode_ = nullptr;
    QPushButton *synthWriteBtn_ = nullptr;
    QPushButton *synthAeroBtn_ = nullptr;
    QTableWidget *synthRank_ = nullptr;
    PlanformView *synthPlan_ = nullptr;
    QTextBrowser *synthInfo_ = nullptr;
    QProcess *synthProc_ = nullptr;
    QByteArray synthOutBuf_;
    QByteArray synthErrBuf_;
    QStringList synthErrTail_;
    QElapsedTimer synthClock_;
    QTimer synthTick_;
    int synthTotalTicks_ = 0;
    int synthDoneTicks_ = 0;
    int synthFamiliesTotal_ = 0;
    int synthFamiliesDone_ = 0;
    QJsonArray synthRanking_;
    QString synthWrittenCode_;
    int synthWrittenRev_ = 0;
};
