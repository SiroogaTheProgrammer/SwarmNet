#pragma once
// The workspace around the operations screen: the home panel that opens the six areas, and the
// areas that are not operations or design: Simulator, Testing, Code (the code map), Field.

#include <QElapsedTimer>
#include <QJsonObject>
#include <QPixmap>
#include <QProcess>
#include <QTimer>
#include <QWidget>

class QLabel;
class QListWidget;
class QPlainTextEdit;
class QPushButton;
class QDoubleSpinBox;
class QTabWidget;
class QTextBrowser;
class QTreeWidget;
class QComboBox;
class CodeEditor;

// ---------------------------------------------------------------- home
class HomeView : public QWidget {
    Q_OBJECT
public:
    struct Area { QString key, title, line; };
    static QList<Area> areas();  // the six areas, in their order on the home panel (keys 1-6)
    explicit HomeView(QWidget *parent = nullptr);
    void setStatus(int area, const QString &text, bool live = false);
    void setFooter(const QString &text);

signals:
    void areaChosen(int area);  // 0-based, in areas() order

protected:
    void paintEvent(QPaintEvent *) override;
    void mouseMoveEvent(QMouseEvent *e) override;
    void mousePressEvent(QMouseEvent *e) override;
    void keyPressEvent(QKeyEvent *e) override;
    void leaveEvent(QEvent *) override;

private:
    void stepAnim();
    QRectF tileRect(int i) const;
    QStringList status_;
    QList<bool> live_;
    QString footer_;
    QPixmap cardArt_[6];
    int hover_ = -1;
    double hoverFrac_[6] = {};
    QTimer animTimer_;
};

// ---------------------------------------------------------------- a runner for one tool at a time
class RunPanel : public QWidget {
    Q_OBJECT
public:
    explicit RunPanel(QWidget *parent = nullptr);
    // A job button: runs `program args` in the repo. Programs are paths; "python" means the venv.
    QPushButton *addJob(const QString &label, const QString &tip, const QString &program, const QStringList &args);
    void run(const QString &label, const QString &program, const QStringList &args);
    bool busy() const { return proc_.state() != QProcess::NotRunning; }

signals:
    void finished(const QString &label, bool ok);

private:
    QWidget *jobs_;
    QPlainTextEdit *console_;
    QLabel *status_;
    QPushButton *stop_;
    QProcess proc_;
    QString current_;
    QElapsedTimer clock_;
};

// ---------------------------------------------------------------- simulator
class SimulatorArea : public QWidget {
    Q_OBJECT
public:
    explicit SimulatorArea(QWidget *parent = nullptr);
    QString scenario() const;  // repo-relative path of the selected scenario
    double speed() const;
    void showTestSuite();

signals:
    void startLive(const QString &scenario, double speed);
    void stopLive();

private:
    void load();
    QTabWidget *tabs_ = nullptr;
    QListWidget *list_;
    QLabel *title_, *desc_;
    QTextBrowser *briefing_ = nullptr;
    QDoubleSpinBox *speed_;
    RunPanel *runner_;
};

// ---------------------------------------------------------------- testing
class TestingArea : public QWidget {
    Q_OBJECT
public:
    explicit TestingArea(QWidget *parent = nullptr);

private:
    RunPanel *runner_;
    QLabel *summary_;
    QHash<QString, bool> results_;
};

// ---------------------------------------------------------------- code map
class CodeMapArea : public QWidget {
    Q_OBJECT
public:
    explicit CodeMapArea(CodeEditor *editor, QWidget *parent = nullptr);
    void refresh();  // reads the installed extensions and what each needs

private:
    CodeEditor *editor_;
};

// ---------------------------------------------------------------- field (real drones)
class FieldArea : public QWidget {
    Q_OBJECT
public:
    explicit FieldArea(QWidget *parent = nullptr);
    void refresh();

private:
    void showUnit(const QString &tail);
    QComboBox *unit_;
    QLabel *checklist_;
    QJsonObject fleet_;
};
