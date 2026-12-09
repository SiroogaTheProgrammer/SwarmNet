#pragma once
#include <QJsonObject>
#include <QMainWindow>
#include <QPointF>
#include <QSet>
#include <QTimer>

#include "ApiClient.h"
#include "BackendProcess.h"
#include "Theme.h"

class MapView;
class QTableWidget;
class QListWidget;
class QComboBox;
class QDoubleSpinBox;
class QSpinBox;
class QAction;
class QPlainTextEdit;
class QPushButton;
class QLabel;
class ReleasePanel;
class CodeEditor;
class SelfUpdatePanel;
class Plate;
class QTabBar;
class QStackedWidget;
class QSplitter;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    MainWindow();
    // Scripting / docs: connect, log in with a demo account, show a tab, save a screenshot.
    void autoDemoLogin(const QUrl &server, const QString &demoFile, const QString &role);
    void showTab(int index);
    void screenshotLater(const QString &file, int afterMs);
    void setTruthView(bool on);
    void selectDrones(const QSet<int> &ids);
    void setImagery(const QString &name);  // "none", "sim" or "satellite"

protected:
    void closeEvent(QCloseEvent *e) override;

private:
    QWidget *buildOperations();
    void buildToolbar();
    void startBackend();
    void showLogin();
    void poll();
    void applyState(const QJsonObject &st);
    void updateFleet(const QJsonObject &frame, const QJsonArray &fleet);
    void sendCommand(const QString &cmd, const QJsonObject &args = {}, bool withPoint = false);
    void setSelection(const QSet<int> &ids, bool fromFleet);
    void fetchTerrain();
    void askSatelliteLocation();
    void decideSelectedTask(bool approve);
    void updateControls();

    ApiClient api_;
    BackendProcess backend_;
    QTimer poll_;
    bool inFlight_ = false;
    int next_ = 0;
    QSet<int> sel_;
    bool terrainFetched_ = false;
    QPointF picked_;
    bool havePicked_ = false;

    MapView *map_ = nullptr;
    QTableWidget *fleet_ = nullptr;
    QListWidget *tasks_ = nullptr, *events_ = nullptr, *audit_ = nullptr;
    QComboBox *scenario_ = nullptr;
    QDoubleSpinBox *speed_ = nullptr;
    QAction *truthAct_ = nullptr, *pauseAct_ = nullptr, *loginAct_ = nullptr, *logoutAct_ = nullptr;
    QAction *sweepAct_ = nullptr;
    QString scenarioName_;
    QTabBar *modes_ = nullptr;
    QStackedWidget *stack_ = nullptr;
    theme::DotLabel *clock_ = nullptr;
    QLabel *link_ = nullptr;
    QAction *operatorAct_ = nullptr;
    Plate *fleetPlate_ = nullptr, *taskPlate_ = nullptr, *cmdPlate_ = nullptr;
    QPushButton *rtbBtn_, *resumeBtn_, *investigateBtn_, *lostBtn_, *approveBtn_, *rejectBtn_;
    QPushButton *gotoBtn_, *holdBtn_, *flightBtn_;
    QDoubleSpinBox *pointX_, *pointY_;
    QSpinBox *altBox_, *speedBox_, *radiusBox_, *durationBox_;
    QLabel *cmdMsg_ = nullptr, *statusLabel_ = nullptr;
    QPlainTextEdit *backendLog_ = nullptr;
    ReleasePanel *releases_ = nullptr;
    CodeEditor *code_ = nullptr;
    SelfUpdatePanel *selfUpdate_ = nullptr;
};
