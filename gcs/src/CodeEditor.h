#pragma once
// Edit SwarmNet code inside the app: file tree of the repo, an editor with line numbers and
// Python/TOML highlighting, save, run the tests or one scenario, and restart the backend so a
// running simulation picks up the change.

#include <QPlainTextEdit>
#include <QProcess>
#include <QWidget>

class QTreeView;
class QFileSystemModel;
class QLabel;
class QPushButton;

class CodeArea : public QPlainTextEdit {
    Q_OBJECT
public:
    explicit CodeArea(QWidget *parent = nullptr);
    int gutterWidth() const;
    void paintGutter(QPaintEvent *e);

protected:
    void resizeEvent(QResizeEvent *e) override;
    void keyPressEvent(QKeyEvent *e) override;

private:
    QWidget *gutter_;
};

class CodeEditor : public QWidget {
    Q_OBJECT
public:
    explicit CodeEditor(QWidget *parent = nullptr);
    bool maybeSave();
    void showFolder(const QString &dir);  // the file tree shows this folder (the code map's sections)
    void openFile(const QString &path) { open(path); }

signals:
    void restartBackendRequested();

private:
    void open(const QString &path);
    bool save();
    void runTool(const QString &title, const QStringList &args);

    QTreeView *tree_;
    QFileSystemModel *model_;
    CodeArea *edit_;
    QPlainTextEdit *console_;
    QLabel *file_;
    QPushButton *saveBtn_, *testBtn_, *scenarioBtn_, *restartBtn_;
    QString path_;
    QProcess proc_;
};
