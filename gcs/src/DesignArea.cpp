#include "DesignArea.h"

#include "Figures.h"
#include "Paths.h"
#include "Plate.h"
#include "Py.h"
#include "Theme.h"

#include <QComboBox>
#include <QDate>
#include <QDateEdit>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QRegularExpression>
#include <QRegularExpressionValidator>
#include <QScrollArea>
#include <QSpinBox>
#include <QSplitter>
#include <QStackedWidget>
#include <QTabWidget>
#include <QTextBrowser>
#include <QVBoxLayout>
#include <utility>

using namespace theme;

namespace {
QPushButton *cmdButton(const QString &text, const char *kind = "command") {
    auto *b = new QPushButton(text);
    b->setProperty("kind", kind);
    return b;
}
QTextBrowser *infoBox() {
    auto *t = new QTextBrowser;
    t->setOpenLinks(false);
    t->setFont(ui(10.5));
    t->document()->setDefaultStyleSheet(QStringLiteral(
        "table { border-collapse: collapse; } td, th { padding: 3px 10px 3px 0; } th { color: %1; text-align: left; font-weight: normal; }"
        "h3 { color: %2; font-size: 10pt; font-weight: normal; margin: 14px 0 6px 0; } .ok { color: %3; } .bad { color: %4; } .warn { color: %5; } .dim { color: %1; }")
        .arg(kDim.name(), kDim.name(), kAcid.name(), kSignal.name(), kWarn.name()));
    return t;
}
QString f(double v, int prec = 2) { return QString::number(v, 'f', prec); }
QString esc(const QString &s) { return s.toHtmlEscaped(); }
QString tomlString(QString s) { return QLatin1Char('"') + s.replace(QLatin1Char('\\'), QStringLiteral("\\\\")).replace(QLatin1Char('"'), QStringLiteral("\\\"")) + QLatin1Char('"'); }
QColor kindColor(const QString &k) {
    if (k == QStringLiteral("flight")) return kAcid;
    if (k == QStringLiteral("incident") || k == QStringLiteral("retired")) return kSignal;
    if (k == QStringLiteral("repair") || k == QStringLiteral("parts")) return kWarn;
    if (k == QStringLiteral("built") || k == QStringLiteral("software")) return kBone;
    return kDim;
}
// Replace `key = ...` inside the [model] table only (other tables reuse names like `name`).
QString setModelField(QString text, const QString &key, const QString &value) {
    const int start = text.indexOf(QStringLiteral("[model]"));
    if (start < 0) return text;
    int end = text.indexOf(QRegularExpression(QStringLiteral("\\n\\[")), start + 7);
    if (end < 0) end = int(text.size());
    QString block = text.mid(start, end - start);
    const QRegularExpression re(QStringLiteral("^%1\\s*=.*$").arg(key), QRegularExpression::MultilineOption);
    if (block.contains(re)) block.replace(re, key + QStringLiteral(" = ") + value);
    else block += QLatin1Char('\n') + key + QStringLiteral(" = ") + value;
    return text.left(start) + block + text.mid(end);
}
const QStringList kTypes = {QStringLiteral("fixed_wing"), QStringLiteral("flying_wing"), QStringLiteral("quadplane")};
const QStringList kLogKinds = {QStringLiteral("flight"), QStringLiteral("built"), QStringLiteral("software"), QStringLiteral("repair"),
                               QStringLiteral("parts"), QStringLiteral("incident"), QStringLiteral("inspection"), QStringLiteral("note"),
                               QStringLiteral("retired")};
}  // namespace

DesignArea::DesignArea(QWidget *parent) : QWidget(parent) {
    tabs_ = new QTabWidget;
    tabs_->addTab(buildModels(), tr("MODELS"));
    tabs_->addTab(buildUnits(), tr("UNITS · LOGBOOK"));
    tabs_->addTab(buildAero(), tr("AERODYNAMICS"));
    tabs_->addTab(buildHistory(), tr("DESIGN HISTORY"));
    theme::sizeToCurrentPage(tabs_->findChild<QStackedWidget *>());
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(tabs_);
    refresh();
}

void DesignArea::showTab(int index) { tabs_->setCurrentIndex(index); }
QString DesignArea::fleetDir() const { return paths::repoRoot() + QStringLiteral("/fleet"); }
int DesignArea::modelCount() const { return int(list_.value(QStringLiteral("models")).toArray().size()); }
int DesignArea::unitCount() const { return int(list_.value(QStringLiteral("units")).toArray().size()); }

void DesignArea::refresh() {
    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("list")}, [this](const QJsonDocument &doc, const QString &err) {
        if (doc.isNull()) {
            modelHead_->setText(tr("Cannot read the fleet: %1").arg(err));
            return;
        }
        list_ = doc.object();
        const QString keepModel = models_->currentItem() ? models_->currentItem()->data(Qt::UserRole).toString() : QString();
        const QString keepUnit = units_->currentItem() ? units_->currentItem()->data(Qt::UserRole).toString() : QString();
        models_->clear();
        for (QComboBox *c : {aeroModel_, historyModel_}) c->blockSignals(true), c->clear();
        for (const QJsonValue &v : list_.value(QStringLiteral("models")).toArray()) {
            const QJsonObject m = v.toObject();
            const QString code = m.value(QStringLiteral("codename")).toString();
            auto *it = new QListWidgetItem(QStringLiteral("%1   %2\n      %3 · REV %4 · %5 KG").arg(code, m.value(QStringLiteral("name")).toString().toUpper(),
                                                                                                  m.value(QStringLiteral("type")).toString().toUpper().replace(QLatin1Char('_'), QLatin1Char('-')))
                                               .arg(m.value(QStringLiteral("latest")).toInt()).arg(f(m.value(QStringLiteral("mass_kg")).toDouble())));
            it->setData(Qt::UserRole, code);
            models_->addItem(it);
            aeroModel_->addItem(code);
            historyModel_->addItem(code);
        }
        for (QComboBox *c : {aeroModel_, historyModel_}) c->blockSignals(false);
        units_->clear();
        for (const QJsonValue &v : list_.value(QStringLiteral("units")).toArray()) {
            const QJsonObject u = v.toObject();
            auto *it = new QListWidgetItem(QStringLiteral("%1   %2 REV %3\n      NODE %4 · %5 · %6 H").arg(u.value(QStringLiteral("tail")).toString(), u.value(QStringLiteral("model")).toString())
                                               .arg(u.value(QStringLiteral("revision")).toInt()).arg(u.value(QStringLiteral("node_id")).toInt())
                                               .arg(u.value(QStringLiteral("status")).toString().toUpper(), f(u.value(QStringLiteral("flight_hours")).toDouble(), 1)));
            it->setData(Qt::UserRole, u.value(QStringLiteral("tail")).toString());
            units_->addItem(it);
        }
        auto select = [](QListWidget *l, const QString &key) {
            for (int i = 0; i < l->count(); ++i)
                if (l->item(i)->data(Qt::UserRole).toString() == key) return l->setCurrentRow(i);
            if (l->count()) l->setCurrentRow(0);
        };
        select(models_, keepModel);
        select(units_, keepUnit);
        if (units_->count() == 0) {
            unitHead_->setText(tr("No units yet: NEW UNIT registers a physical aircraft built to one of your models."));
            logbook_->setEntries({}, tr("NO LOGBOOK"));
        }
        aeroModel_->setCurrentText(keepModel.isEmpty() ? aeroModel_->itemText(0) : keepModel);
        fillAeroRevisions(aeroModel_->currentText());
        showHistory(historyModel_->currentText());
        if (!pendingAnalyse_.isEmpty()) analyseModel(std::exchange(pendingAnalyse_, QString()));
        emit fleetChanged(modelCount(), unitCount());
    });
}

// ================================================================ models
QWidget *DesignArea::buildModels() {
    models_ = new QListWidget;
    models_->setFont(ui(11));
    connect(models_, &QListWidget::currentRowChanged, this, [this]() {
        if (models_->currentItem()) showModel(models_->currentItem()->data(Qt::UserRole).toString());
    });
    auto *newModel = cmdButton(tr("NEW MODEL"));
    newModel->setToolTip(tr("Start a design from a template or one of your models"));
    auto *newRev = cmdButton(tr("NEW REVISION"));
    newRev->setToolTip(tr("Copy the latest revision to the next number and open it for editing"));
    auto *edit = cmdButton(tr("EDIT FILE"), "");
    connect(newModel, &QPushButton::clicked, this, &DesignArea::newModel);
    connect(newRev, &QPushButton::clicked, this, &DesignArea::newRevision);
    connect(edit, &QPushButton::clicked, this, [this]() {
        const QString path = shownModel_.value(QStringLiteral("path")).toString();
        if (!path.isEmpty()) emit editFile(path);
    });
    auto *left = new Plate(tr("Models"));
    left->body()->addWidget(models_, 1);
    auto *lb = new QGridLayout;
    lb->addWidget(newModel, 0, 0);
    lb->addWidget(newRev, 0, 1);
    lb->addWidget(edit, 1, 0, 1, 2);
    left->body()->addLayout(lb);
    left->setMinimumWidth(240);

    modelRev_ = new QComboBox;
    connect(modelRev_, &QComboBox::activated, this, [this]() {
        if (models_->currentItem()) showModel(models_->currentItem()->data(Qt::UserRole).toString(), modelRev_->currentData().toInt());
    });
    modelHead_ = new QLabel;
    modelHead_->setWordWrap(true);
    modelHead_->setFont(ui(11));
    planform_ = new PlanformView;
    modelInfo_ = infoBox();
    auto *analyse = cmdButton(tr("ANALYSE AERODYNAMICS"), "primary");
    connect(analyse, &QPushButton::clicked, this, [this]() {
        analyseModel(shownModel_.value(QStringLiteral("codename")).toString(), shownModel_.value(QStringLiteral("revision")).toInt());
    });
    auto *right = new Plate(tr("Model"));
    auto *top = new QHBoxLayout;
    top->addWidget(modelHead_, 1);
    top->addWidget(modelRev_);
    top->addWidget(analyse);
    right->body()->addLayout(top);
    auto *split = new QSplitter;
    split->addWidget(planform_);
    split->addWidget(modelInfo_);
    split->setSizes({520, 520});
    right->body()->addWidget(split, 1);

    auto *page = new QSplitter;
    page->addWidget(left);
    page->addWidget(right);
    page->setSizes({380, 1100});
    return page;
}

void DesignArea::showModel(const QString &codename, int revision) {
    QStringList args{QStringLiteral("show"), codename};
    if (revision > 0) args << QStringLiteral("--rev") << QString::number(revision);
    py::json(this, QStringLiteral("swarmnet.design"), args, [this, codename, revision](const QJsonDocument &doc, const QString &err) {
        if (doc.isNull()) {
            modelHead_->setText(err);
            return;
        }
        const QJsonObject m = shownModel_ = doc.object();
        int latest = 0;
        for (const QJsonValue &v : list_.value(QStringLiteral("models")).toArray())
            if (v.toObject().value(QStringLiteral("codename")).toString() == codename) latest = v.toObject().value(QStringLiteral("latest")).toInt();
        if (revision == 0 || modelRev_->count() != latest) {
            modelRev_->clear();
            for (int r = latest; r >= 1; --r) modelRev_->addItem(tr("REV %1").arg(r), r);
        }
        modelRev_->setCurrentIndex(modelRev_->findData(m.value(QStringLiteral("revision")).toInt()));
        modelHead_->setText(QStringLiteral("<span style='font-size:15pt;color:%1'>%2</span>&nbsp;&nbsp;<span style='color:%3'>%4 · %5 · AUTOPILOT %6</span><br><span style='color:%7'>%8</span>")
                                .arg(kBone.name(), esc(m.value(QStringLiteral("name")).toString().toUpper()), kAcid.name(), codename,
                                     m.value(QStringLiteral("type")).toString().toUpper().replace(QLatin1Char('_'), QLatin1Char('-')),
                                     m.value(QStringLiteral("autopilot")).toString().toUpper(), kDim.name(), esc(m.value(QStringLiteral("notes")).toString())));
        planform_->setModel(m.value(QStringLiteral("surfaces")).toArray(), m.value(QStringLiteral("cg_x")).toDouble());

        QString h;
        h += QStringLiteral("<h3>FINDINGS</h3>");
        const QJsonArray findings = m.value(QStringLiteral("findings")).toArray();
        if (findings.isEmpty()) h += QStringLiteral("<div class='ok'>■ no problems found</div>");
        for (const QJsonValue &fv : findings) {
            const QJsonObject fo = fv.toObject();
            const QString lvl = fo.value(QStringLiteral("level")).toString();
            h += QStringLiteral("<div class='%1'>%2 %3</div>").arg(lvl == QStringLiteral("error") ? QStringLiteral("bad") : lvl == QStringLiteral("warning") ? QStringLiteral("warn") : QStringLiteral("dim"),
                                                                 lvl == QStringLiteral("info") ? QStringLiteral("·") : QStringLiteral("■"), esc(fo.value(QStringLiteral("text")).toString()));
        }
        h += QStringLiteral("<h3>LIFTING SURFACES</h3><table><tr><th>NAME</th><th>ROLE</th><th>SPAN</th><th>AREA</th><th>AR</th><th>AIRFOIL</th></tr>");
        for (const QJsonValue &sv : m.value(QStringLiteral("surfaces")).toArray()) {
            const QJsonObject s = sv.toObject();
            h += QStringLiteral("<tr><td>%1</td><td class='dim'>%2</td><td>%3 m</td><td>%4 m²</td><td>%5</td><td>%6</td></tr>")
                     .arg(esc(s.value(QStringLiteral("name")).toString()), s.value(QStringLiteral("role")).toString(), f(s.value(QStringLiteral("span")).toDouble()),
                          f(s.value(QStringLiteral("area")).toDouble(), 3), f(s.value(QStringLiteral("aspect_ratio")).toDouble(), 1), s.value(QStringLiteral("airfoil")).toString());
        }
        h += QStringLiteral("</table><h3>MASS · %1 KG · CG %2 M AFT OF DATUM</h3><table><tr><th>ITEM</th><th>KG</th><th>X</th></tr>")
                 .arg(f(m.value(QStringLiteral("mass_kg")).toDouble()), f(m.value(QStringLiteral("cg_x")).toDouble(), 3));
        for (const QJsonValue &iv : m.value(QStringLiteral("mass_items")).toArray()) {
            const QJsonObject i = iv.toObject();
            h += QStringLiteral("<tr><td>%1</td><td>%2</td><td class='dim'>%3</td></tr>").arg(esc(i.value(QStringLiteral("name")).toString()), f(i.value(QStringLiteral("kg")).toDouble(), 3),
                                                                                          f(i.value(QStringLiteral("x")).toDouble(), 3));
        }
        h += QStringLiteral("</table><h3>HARDWARE</h3><table>");
        for (const QJsonValue &cv : m.value(QStringLiteral("components")).toArray()) {
            const QJsonObject c = cv.toObject();
            QStringList prov;
            for (const QJsonValue &p : c.value(QStringLiteral("provides")).toArray()) prov << p.toString();
            h += QStringLiteral("<tr><td>%1</td><td class='dim'>%2</td></tr>").arg(esc(c.value(QStringLiteral("name")).toString()), prov.join(QStringLiteral(", ")));
        }
        QStringList have;
        for (const QJsonValue &s : m.value(QStringLiteral("sensors")).toArray()) have << s.toString();
        h += QStringLiteral("</table><h3>SOFTWARE: ONBOARD CORE + EXTENSIONS</h3><div class='ok'>■ onboard core (backbone)</div>");
        const QJsonObject needs = m.value(QStringLiteral("extension_needs")).toObject();
        for (auto it = needs.begin(); it != needs.end(); ++it) {
            QStringList missing, all;
            for (const QJsonValue &n : it.value().toArray()) {
                all << n.toString();
                if (!have.contains(n.toString())) missing << n.toString();
            }
            h += QStringLiteral("<div class='%1'>■ %2 <span class='dim'>%3</span></div>")
                     .arg(missing.isEmpty() ? QStringLiteral("ok") : QStringLiteral("bad"), it.key(),
                          missing.isEmpty() ? (all.isEmpty() ? QString() : QStringLiteral("uses ") + all.join(QStringLiteral(", "))) : QStringLiteral("missing ") + missing.join(QStringLiteral(", ")));
        }
        modelInfo_->setHtml(h);
    });
}

void DesignArea::newModel() {
    QDialog dlg(this);
    dlg.setWindowTitle(tr("NEW MODEL"));
    auto *name = new QLineEdit;
    name->setPlaceholderText(tr("e.g. Kestrel"));
    auto *code = new QLineEdit;
    code->setPlaceholderText(tr("e.g. KST"));
    code->setValidator(new QRegularExpressionValidator(QRegularExpression(QStringLiteral("[A-Z][A-Z0-9]{1,7}")), code));
    auto *from = new QComboBox;
    for (const QJsonValue &v : list_.value(QStringLiteral("models")).toArray()) {
        const QJsonObject m = v.toObject();
        from->addItem(QStringLiteral("%1 · %2").arg(m.value(QStringLiteral("codename")).toString(), m.value(QStringLiteral("name")).toString()), m.value(QStringLiteral("codename")).toString());
    }
    auto *form = new QFormLayout(&dlg);
    form->addRow(tr("NAME"), name);
    form->addRow(tr("CODE NAME"), code);
    form->addRow(tr("START FROM"), from);
    form->addRow(new QLabel(tr("The copy is revision 1 of the new model; edit its geometry, masses and hardware next.")));
    auto *box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    form->addRow(box);
    connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    if (dlg.exec() != QDialog::Accepted || name->text().trimmed().isEmpty() || code->text().size() < 2) return;
    const QString c = code->text();
    if (QDir(fleetDir() + QStringLiteral("/models/") + c).exists()) {
        QMessageBox::warning(this, tr("NEW MODEL"), tr("A model with code name %1 already exists.").arg(c));
        return;
    }
    const QString src = from->currentData().toString();
    QStringList revs = QDir(fleetDir() + QStringLiteral("/models/") + src).entryList({QStringLiteral("rev-*.toml")}, QDir::Files, QDir::Name);
    QFile in(fleetDir() + QStringLiteral("/models/") + src + QLatin1Char('/') + revs.value(revs.size() - 1));
    if (!in.open(QIODevice::ReadOnly)) return;
    QString text = QString::fromUtf8(in.readAll());
    // drop the source's leading comment block, put our own header
    QStringList lines = text.split(QLatin1Char('\n'));
    while (!lines.isEmpty() && lines.first().startsWith(QLatin1Char('#'))) lines.removeFirst();
    text = QStringLiteral("# %1 (%2). Axes: x aft from the datum, y right, z up; metres, kilograms.\n").arg(name->text().trimmed(), c) + lines.join(QLatin1Char('\n'));
    text = setModelField(text, QStringLiteral("name"), tomlString(name->text().trimmed()));
    text = setModelField(text, QStringLiteral("codename"), tomlString(c));
    text = setModelField(text, QStringLiteral("revision"), QStringLiteral("1"));
    text = setModelField(text, QStringLiteral("date"), tomlString(QDate::currentDate().toString(Qt::ISODate)));
    text = setModelField(text, QStringLiteral("notes"), tomlString(tr("Started from %1.").arg(src)));
    QDir().mkpath(fleetDir() + QStringLiteral("/models/") + c);
    const QString path = fleetDir() + QStringLiteral("/models/") + c + QStringLiteral("/rev-001.toml");
    QFile out(path);
    if (!out.open(QIODevice::WriteOnly)) return;
    out.write(text.toUtf8());
    out.close();
    refresh();
    emit editFile(path);
}

void DesignArea::newRevision() {
    const QString code = shownModel_.value(QStringLiteral("codename")).toString();
    if (code.isEmpty()) return;
    QStringList revs = QDir(fleetDir() + QStringLiteral("/models/") + code).entryList({QStringLiteral("rev-*.toml")}, QDir::Files, QDir::Name);
    if (revs.isEmpty()) return;
    const int next = revs.size() + 1;
    QFile in(fleetDir() + QStringLiteral("/models/") + code + QLatin1Char('/') + revs.last());
    if (!in.open(QIODevice::ReadOnly)) return;
    QString text = QString::fromUtf8(in.readAll());
    text = setModelField(text, QStringLiteral("revision"), QString::number(next));
    text = setModelField(text, QStringLiteral("date"), tomlString(QDate::currentDate().toString(Qt::ISODate)));
    text = setModelField(text, QStringLiteral("notes"), tomlString(tr("Describe what changed in this revision.")));
    const QString path = fleetDir() + QStringLiteral("/models/%1/rev-%2.toml").arg(code).arg(next, 3, 10, QLatin1Char('0'));
    QFile out(path);
    if (!out.open(QIODevice::WriteOnly)) return;
    out.write(text.toUtf8());
    out.close();
    refresh();
    emit editFile(path);
}

// ================================================================ units
QWidget *DesignArea::buildUnits() {
    units_ = new QListWidget;
    units_->setFont(ui(11));
    connect(units_, &QListWidget::currentRowChanged, this, [this]() {
        if (units_->currentItem()) showUnit(units_->currentItem()->data(Qt::UserRole).toString());
    });
    auto *newUnit = cmdButton(tr("NEW UNIT"));
    newUnit->setToolTip(tr("Register a physical aircraft built to a model revision"));
    auto *addLog = cmdButton(tr("ADD LOG ENTRY"));
    auto *edit = cmdButton(tr("EDIT FILE"), "");
    connect(newUnit, &QPushButton::clicked, this, &DesignArea::newUnit);
    connect(addLog, &QPushButton::clicked, this, &DesignArea::addLogEntry);
    connect(edit, &QPushButton::clicked, this, [this]() {
        if (units_->currentItem()) emit editFile(fleetDir() + QStringLiteral("/units/") + units_->currentItem()->data(Qt::UserRole).toString() + QStringLiteral(".toml"));
    });
    auto *left = new Plate(tr("Units"));
    left->body()->addWidget(units_, 1);
    auto *lb = new QGridLayout;
    lb->addWidget(newUnit, 0, 0);
    lb->addWidget(addLog, 0, 1);
    lb->addWidget(edit, 1, 0, 1, 2);
    left->body()->addLayout(lb);
    left->setMinimumWidth(240);
    unitHead_ = new QLabel;
    unitHead_->setWordWrap(true);
    unitHead_->setFont(ui(11));
    logbook_ = new TimelineView;
    auto *scroll = new QScrollArea;
    scroll->setWidget(logbook_);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto *right = new Plate(tr("Logbook"));
    right->body()->addWidget(unitHead_);
    right->body()->addWidget(scroll, 1);
    auto *page = new QSplitter;
    page->addWidget(left);
    page->addWidget(right);
    page->setSizes({380, 1100});
    return page;
}

QJsonObject DesignArea::unitJson(const QString &tail) const {
    for (const QJsonValue &v : list_.value(QStringLiteral("units")).toArray())
        if (v.toObject().value(QStringLiteral("tail")).toString() == tail) return v.toObject();
    return {};
}

void DesignArea::showUnit(const QString &tail) {
    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("unit"), tail}, [this](const QJsonDocument &doc, const QString &err) {
        if (doc.isNull()) {
            unitHead_->setText(err);
            return;
        }
        const QJsonObject u = doc.object();
        unitHead_->setText(QStringLiteral("<span style='font-size:15pt;color:%1'>%2</span>&nbsp;&nbsp;<span style='color:%3'>%4 REV %5 · NODE %6 · %7 · %8 FLIGHT HOURS</span>%9")
                               .arg(kBone.name(), u.value(QStringLiteral("tail")).toString(), kAcid.name(), u.value(QStringLiteral("model")).toString())
                               .arg(u.value(QStringLiteral("revision")).toInt()).arg(u.value(QStringLiteral("node_id")).toInt())
                               .arg(u.value(QStringLiteral("status")).toString().toUpper(), f(u.value(QStringLiteral("flight_hours")).toDouble(), 1),
                                    u.value(QStringLiteral("name")).toString().isEmpty() ? QString() : QStringLiteral("<br><span style='color:%1'>%2</span>").arg(kDim.name(), esc(u.value(QStringLiteral("name")).toString()))));
        QList<TimelineView::Entry> entries;
        const QJsonArray log = u.value(QStringLiteral("log")).toArray();
        for (int i = int(log.size()) - 1; i >= 0; --i) {  // newest first
            const QJsonObject e = log[i].toObject();
            const QString kind = e.value(QStringLiteral("kind")).toString();
            QString title;
            if (e.value(QStringLiteral("hours")).toDouble() > 0) title = QStringLiteral("%1 H").arg(f(e.value(QStringLiteral("hours")).toDouble(), 2));
            if (!e.value(QStringLiteral("software")).toString().isEmpty()) title = QStringLiteral("V") + e.value(QStringLiteral("software")).toString();
            entries.append({e.value(QStringLiteral("date")).toString(), kind, title, {e.value(QStringLiteral("text")).toString()}, kindColor(kind)});
        }
        logbook_->setEntries(entries, tr("NO LOG ENTRIES YET"));
    });
}

void DesignArea::newUnit() {
    if (list_.value(QStringLiteral("models")).toArray().isEmpty()) return;
    QDialog dlg(this);
    dlg.setWindowTitle(tr("NEW UNIT"));
    auto *model = new QComboBox;
    for (const QJsonValue &v : list_.value(QStringLiteral("models")).toArray()) model->addItem(v.toObject().value(QStringLiteral("codename")).toString(), v.toObject().value(QStringLiteral("latest")).toInt());
    auto *rev = new QSpinBox;
    auto *tail = new QLineEdit;
    auto *node = new QSpinBox;
    node->setRange(1, 250);
    auto *name = new QLineEdit;
    name->setPlaceholderText(tr("optional nickname"));
    QSet<int> usedNodes;
    QSet<QString> usedTails;
    for (const QJsonValue &v : list_.value(QStringLiteral("units")).toArray()) {
        usedNodes.insert(v.toObject().value(QStringLiteral("node_id")).toInt());
        usedTails.insert(v.toObject().value(QStringLiteral("tail")).toString());
    }
    int n = 1;
    while (usedNodes.contains(n)) ++n;
    node->setValue(n);
    auto update = [&]() {
        rev->setRange(1, model->currentData().toInt());
        rev->setValue(model->currentData().toInt());
        int k = 1;
        while (usedTails.contains(QStringLiteral("%1-%2").arg(model->currentText()).arg(k, 2, 10, QLatin1Char('0')))) ++k;
        tail->setText(QStringLiteral("%1-%2").arg(model->currentText()).arg(k, 2, 10, QLatin1Char('0')));
    };
    connect(model, &QComboBox::currentIndexChanged, &dlg, update);
    update();
    auto *form = new QFormLayout(&dlg);
    form->addRow(tr("MODEL"), model);
    form->addRow(tr("BUILT TO REVISION"), rev);
    form->addRow(tr("TAIL NUMBER"), tail);
    form->addRow(tr("SWARM NODE ID"), node);
    form->addRow(tr("NAME"), name);
    auto *box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    form->addRow(box);
    connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    if (dlg.exec() != QDialog::Accepted || tail->text().trimmed().isEmpty()) return;
    const QString path = fleetDir() + QStringLiteral("/units/") + tail->text().trimmed() + QStringLiteral(".toml");
    if (QFile::exists(path) || usedNodes.contains(node->value())) {
        QMessageBox::warning(this, tr("NEW UNIT"), tr("That tail number or node id is already in use."));
        return;
    }
    QFile out(path);
    if (!out.open(QIODevice::WriteOnly)) return;
    const QString today = QDate::currentDate().toString(Qt::ISODate);
    out.write(QStringLiteral("[unit]\ntail = %1\nname = %2\nmodel = %3\nrevision = %4\nnode_id = %5\nstatus = \"building\"\n\n[[log]]\ndate = %6\nkind = \"built\"\ntext = %7\n")
                  .arg(tomlString(tail->text().trimmed()), tomlString(name->text().trimmed()), tomlString(model->currentText()))
                  .arg(rev->value()).arg(node->value())
                  .arg(tomlString(today), tomlString(tr("Registered; build started to rev %1.").arg(rev->value())))
                  .toUtf8());
    out.close();
    refresh();
}

void DesignArea::addLogEntry() {
    if (!units_->currentItem()) return;
    const QString tail = units_->currentItem()->data(Qt::UserRole).toString();
    QDialog dlg(this);
    dlg.setWindowTitle(tr("LOG ENTRY · %1").arg(tail));
    auto *date = new QDateEdit(QDate::currentDate());
    date->setDisplayFormat(QStringLiteral("yyyy-MM-dd"));
    date->setCalendarPopup(true);
    auto *kind = new QComboBox;
    kind->addItems(kLogKinds);
    auto *text = new QLineEdit;
    auto *hours = new QDoubleSpinBox;
    hours->setRange(0, 100);
    hours->setDecimals(2);
    hours->setSuffix(tr(" h"));
    auto *sw = new QLineEdit;
    sw->setPlaceholderText(tr("e.g. 1.1.0 (software entries)"));
    auto *form = new QFormLayout(&dlg);
    form->addRow(tr("DATE"), date);
    form->addRow(tr("KIND"), kind);
    form->addRow(tr("WHAT HAPPENED"), text);
    form->addRow(tr("FLIGHT TIME"), hours);
    form->addRow(tr("SOFTWARE"), sw);
    auto *box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    form->addRow(box);
    connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    dlg.resize(560, dlg.sizeHint().height());
    if (dlg.exec() != QDialog::Accepted || text->text().trimmed().isEmpty()) return;
    QFile file(fleetDir() + QStringLiteral("/units/") + tail + QStringLiteral(".toml"));
    if (!file.open(QIODevice::Append)) return;
    QString entry = QStringLiteral("\n[[log]]\ndate = %1\nkind = %2\ntext = %3\n").arg(tomlString(date->date().toString(Qt::ISODate)), tomlString(kind->currentText()), tomlString(text->text().trimmed()));
    if (hours->value() > 0) entry += QStringLiteral("hours = %1\n").arg(hours->value());
    if (!sw->text().trimmed().isEmpty()) entry += QStringLiteral("software = %1\n").arg(tomlString(sw->text().trimmed()));
    file.write(entry.toUtf8());
    file.close();
    refresh();
}

// ================================================================ aerodynamics
QWidget *DesignArea::buildAero() {
    aeroModel_ = new QComboBox;
    aeroRev_ = new QComboBox;
    connect(aeroModel_, &QComboBox::currentTextChanged, this, &DesignArea::fillAeroRevisions);
    aeroAlt_ = new QDoubleSpinBox;
    aeroAlt_->setRange(0, 5000);
    aeroAlt_->setDecimals(0);
    aeroAlt_->setSingleStep(250);
    aeroAlt_->setPrefix(tr("ALT "));
    aeroAlt_->setSuffix(tr(" M"));
    analyseBtn_ = cmdButton(tr("ANALYSE"), "primary");
    connect(analyseBtn_, &QPushButton::clicked, this, &DesignArea::runAnalysis);
    aeroStatus_ = new QLabel(tr("Pick a model and press ANALYSE: vortex lattice over every lifting surface, then trim, stall, stability and performance."));
    aeroStatus_->setObjectName(QStringLiteral("dim"));
    aeroStatus_->setWordWrap(true);
    aeroPlan_ = new PlanformView;
    aeroNumbers_ = infoBox();
    powerChart_ = new ChartView;
    ldChart_ = new ChartView;
    liftChart_ = new ChartView;
    spanChart_ = new ChartView;
    powerChart_->setLabels(tr("Power needed vs speed"), tr("airspeed m/s"), tr("electrical W"));
    ldChart_->setLabels(tr("Lift / drag vs speed"), tr("airspeed m/s"), tr("L/D"));
    liftChart_->setLabels(tr("Lift and pitch vs angle"), tr("angle of attack deg"), tr("CL · Cm×10"));
    spanChart_->setLabels(tr("Wing loading along the span at trim"), tr("span station m"), tr("section cl"));

    auto *bar = new QHBoxLayout;
    bar->addWidget(aeroModel_);
    bar->addWidget(aeroRev_);
    bar->addWidget(aeroAlt_);
    bar->addWidget(analyseBtn_);
    bar->addWidget(aeroStatus_, 1);
    auto *left = new QSplitter(Qt::Vertical);
    left->addWidget(aeroPlan_);
    left->addWidget(aeroNumbers_);
    left->setSizes({330, 420});
    auto *charts = new QWidget;
    auto *cg = new QGridLayout(charts);
    cg->setContentsMargins(0, 0, 0, 0);
    cg->setSpacing(8);
    cg->addWidget(powerChart_, 0, 0);
    cg->addWidget(ldChart_, 0, 1);
    cg->addWidget(liftChart_, 1, 0);
    cg->addWidget(spanChart_, 1, 1);
    auto *split = new QSplitter;
    split->addWidget(left);
    split->addWidget(charts);
    split->setSizes({470, 1000});
    auto *plate = new Plate(tr("Aerodynamics"));
    plate->body()->addLayout(bar);
    plate->body()->addWidget(split, 1);
    return plate;
}

void DesignArea::fillAeroRevisions(const QString &codename) {
    aeroRev_->clear();
    for (const QJsonValue &v : list_.value(QStringLiteral("models")).toArray())
        if (v.toObject().value(QStringLiteral("codename")).toString() == codename)
            for (int r = v.toObject().value(QStringLiteral("latest")).toInt(); r >= 1; --r) aeroRev_->addItem(tr("REV %1").arg(r), r);
}

void DesignArea::analyseModel(const QString &codename, int revision) {
    tabs_->setCurrentIndex(2);
    if (list_.isEmpty()) {
        pendingAnalyse_ = codename;
        return;
    }
    aeroModel_->setCurrentText(codename);
    if (revision > 0) aeroRev_->setCurrentIndex(aeroRev_->findData(revision));
    runAnalysis();
}

void DesignArea::runAnalysis() {
    const QString code = aeroModel_->currentText();
    if (code.isEmpty()) return;
    analyseBtn_->setEnabled(false);
    aeroStatus_->setText(tr("Solving the vortex lattice for %1…").arg(code));
    QStringList args{QStringLiteral("analyse"), code, QStringLiteral("--alt"), QString::number(aeroAlt_->value())};
    if (aeroRev_->currentData().toInt() > 0) args << QStringLiteral("--rev") << QString::number(aeroRev_->currentData().toInt());
    // surfaces for the drawing come from `show`; the report adds panels and loading
    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("show"), code, QStringLiteral("--rev"), QString::number(aeroRev_->currentData().toInt())},
             [this, args](const QJsonDocument &shown, const QString &) {
        py::json(this, QStringLiteral("swarmnet.design"), args, [this, shown](const QJsonDocument &doc, const QString &err) {
            analyseBtn_->setEnabled(true);
            if (doc.isNull()) {
                aeroStatus_->setText(tr("Analysis failed: %1").arg(err));
                return;
            }
            const QJsonObject r = doc.object();
            const QJsonObject g = r.value(QStringLiteral("geometry")).toObject(), st = r.value(QStringLiteral("stability")).toObject();
            const QJsonObject tr_ = r.value(QStringLiteral("trim")).toObject(), sl = r.value(QStringLiteral("stall")).toObject();
            const QJsonObject p = r.value(QStringLiteral("performance")).toObject();
            aeroStatus_->setText(tr("%1 panels · %2").arg(g.value(QStringLiteral("panels")).toInt()).arg(r.value(QStringLiteral("model")).toObject().value(QStringLiteral("name")).toString()));
            aeroPlan_->setModel(shown.object().value(QStringLiteral("surfaces")).toArray(), g.value(QStringLiteral("cg_x")).toDouble());
            aeroPlan_->setReport(r);

            auto row = [](const QString &k, const QString &v, const QString &cls = QString()) {
                return QStringLiteral("<tr><th>%1</th><td class='%3'>%2</td></tr>").arg(k, v, cls);
            };
            const double sm = st.value(QStringLiteral("static_margin")).toDouble();
            QString h = QStringLiteral("<h3>VERDICT</h3>");
            const QJsonArray warnings = r.value(QStringLiteral("warnings")).toArray();
            if (warnings.isEmpty()) h += QStringLiteral("<div class='ok'>■ stable, trims, no warnings</div>");
            for (const QJsonValue &w : warnings) h += QStringLiteral("<div class='warn'>■ %1</div>").arg(esc(w.toString()));
            h += QStringLiteral("<h3>FLIGHT</h3><table>");
            h += row(tr("STALL"), QStringLiteral("%1 m/s · CLmax %2 · first at %3% of %4").arg(f(p.value(QStringLiteral("v_stall")).toDouble(), 1), f(sl.value(QStringLiteral("cl_max")).toDouble()),
                                                                                                QString::number(qRound(sl.value(QStringLiteral("station")).toDouble() * 100)), sl.value(QStringLiteral("surface")).toString()));
            h += row(tr("TRIM (HANDS OFF)"), tr_.value(QStringLiteral("v")).isNull() ? tr("none") : QStringLiteral("%1 m/s at %2°").arg(f(tr_.value(QStringLiteral("v")).toDouble(), 1), f(tr_.value(QStringLiteral("alpha_deg")).toDouble(), 1)),
                     tr_.value(QStringLiteral("v")).isNull() ? QStringLiteral("bad") : QString());
            h += row(tr("BEST GLIDE"), QStringLiteral("L/D %1 at %2 m/s · sink %3 m/s").arg(f(p.value(QStringLiteral("ld_max")).toDouble(), 1), f(p.value(QStringLiteral("v_best_glide")).toDouble(), 1), f(p.value(QStringLiteral("sink_mps")).toDouble())));
            h += row(tr("LOITER"), QStringLiteral("%1 W at %2 m/s").arg(f(p.value(QStringLiteral("p_cruise_w")).toDouble(), 0), f(p.value(QStringLiteral("v_loiter")).toDouble(), 1)));
            h += row(tr("ENDURANCE"), QStringLiteral("%1 min").arg(f(p.value(QStringLiteral("endurance_min")).toDouble(), 0)), QStringLiteral("ok"));
            h += row(tr("RANGE"), QStringLiteral("%1 km at %2 m/s").arg(f(p.value(QStringLiteral("range_km")).toDouble(), 1), f(p.value(QStringLiteral("v_best_range")).toDouble(), 1)));
            h += row(tr("TOP SPEED"), p.value(QStringLiteral("v_max_level")).isNull() ? tr("n/a") : QStringLiteral("%1 m/s").arg(f(p.value(QStringLiteral("v_max_level")).toDouble(), 1)));
            h += row(tr("CLIMB"), QStringLiteral("%1 m/s at %2 m/s").arg(f(p.value(QStringLiteral("climb_mps")).toDouble(), 1), f(p.value(QStringLiteral("v_climb")).toDouble(), 1)));
            for (const QJsonValue &tv : p.value(QStringLiteral("turns")).toArray()) {
                const QJsonObject t = tv.toObject();
                h += row(tr("TURN %1°").arg(t.value(QStringLiteral("bank_deg")).toInt()), QStringLiteral("radius %1 m at %2 m/s").arg(f(t.value(QStringLiteral("radius_m")).toDouble(), 0), f(t.value(QStringLiteral("v")).toDouble(), 1)));
            }
            h += row(tr("THRUST / WEIGHT"), f(p.value(QStringLiteral("thrust_to_weight")).toDouble()));
            const QJsonObject hover = r.value(QStringLiteral("hover")).toObject();
            if (!hover.isEmpty())
                h += row(tr("HOVER"), QStringLiteral("%1 W · %2 min on the battery").arg(f(hover.value(QStringLiteral("power_w")).toDouble(), 0), f(hover.value(QStringLiteral("endurance_min")).toDouble(), 1)));
            h += QStringLiteral("</table><h3>STABILITY</h3><table>");
            h += row(tr("STATIC MARGIN"), QStringLiteral("%1 % of MAC").arg(f(sm * 100, 1)), sm < 0 ? QStringLiteral("bad") : sm < 0.05 || sm > 0.3 ? QStringLiteral("warn") : QStringLiteral("ok"));
            h += row(tr("NEUTRAL POINT"), QStringLiteral("x = %1 m (CG %2 m)").arg(f(st.value(QStringLiteral("x_np")).toDouble(), 3), f(g.value(QStringLiteral("cg_x")).toDouble(), 3)));
            const QJsonArray cgr = st.value(QStringLiteral("cg_range")).toArray();
            if (cgr.size() == 2)
                h += row(tr("CG RANGE"), QStringLiteral("x = %1 to %2 m (%3-%4 % margin)%5")
                                             .arg(f(cgr[0].toDouble(), 3), f(cgr[1].toDouble(), 3))
                                             .arg(qRound(st.value(QStringLiteral("cg_range_margins")).toArray()[0].toDouble() * 100))
                                             .arg(qRound(st.value(QStringLiteral("cg_range_margins")).toArray()[1].toDouble() * 100))
                                             .arg(st.value(QStringLiteral("cm_alpha_fuselage")).toDouble() == 0 ? tr(" · no fuselage moment") : QString()));
            h += row(tr("LIFT SLOPE"), QStringLiteral("%1 /rad").arg(f(st.value(QStringLiteral("cl_alpha")).toDouble())));
            h += row(tr("Cm_α"), f(st.value(QStringLiteral("cm_alpha")).toDouble(), 3), st.value(QStringLiteral("cm_alpha")).toDouble() < 0 ? QStringLiteral("ok") : QStringLiteral("bad"));
            h += row(tr("Cn_β WEATHERCOCK"), f(st.value(QStringLiteral("cn_beta")).toDouble(), 3), st.value(QStringLiteral("cn_beta")).toDouble() > 0 ? QStringLiteral("ok") : QStringLiteral("bad"));
            h += row(tr("Cl_β DIHEDRAL EFFECT"), f(st.value(QStringLiteral("cl_beta")).toDouble(), 3), st.value(QStringLiteral("cl_beta")).toDouble() < 0 ? QStringLiteral("ok") : QStringLiteral("bad"));
            h += QStringLiteral("</table><h3>GEOMETRY</h3><table>");
            h += row(tr("WING"), QStringLiteral("%1 m² · span %2 m · AR %3 · MAC %4 m").arg(f(g.value(QStringLiteral("s_ref")).toDouble(), 3), f(g.value(QStringLiteral("b_ref")).toDouble()),
                                                                                       f(g.value(QStringLiteral("aspect_ratio")).toDouble(), 1), f(g.value(QStringLiteral("c_ref")).toDouble(), 3)));
            h += row(tr("MASS"), QStringLiteral("%1 kg · wing loading %2 kg/m²").arg(f(g.value(QStringLiteral("mass_kg")).toDouble()), f(g.value(QStringLiteral("wing_loading_kg_m2")).toDouble(), 1)));
            h += QStringLiteral("</table><p class='dim'>Linear aerodynamics: no post-stall, induced drag within about 5 %, constant propeller efficiency, still air.</p>");
            aeroNumbers_->setHtml(h);

            fillAeroCharts(r, powerChart_, ldChart_, liftChart_, spanChart_);
        });
    });
}

// ================================================================ history
QWidget *DesignArea::buildHistory() {
    historyModel_ = new QComboBox;
    connect(historyModel_, &QComboBox::currentTextChanged, this, &DesignArea::showHistory);
    history_ = new TimelineView;
    auto *scroll = new QScrollArea;
    scroll->setWidget(history_);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto *plate = new Plate(tr("Design history"));
    auto *bar = new QHBoxLayout;
    bar->addWidget(historyModel_);
    auto *hint = new QLabel(tr("Every revision, what changed, and what it did to the aircraft's performance."));
    hint->setObjectName(QStringLiteral("dim"));
    bar->addWidget(hint, 1);
    plate->body()->addLayout(bar);
    plate->body()->addWidget(scroll, 1);
    return plate;
}

void DesignArea::showHistory(const QString &codename) {
    if (codename.isEmpty()) return;
    const int request = ++historyRequest_;
    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("history"), codename}, [this, codename, request](const QJsonDocument &doc, const QString &err) {
        if (request != historyRequest_) return;
        if (doc.isNull()) {
            history_->setEntries({}, err);
            return;
        }
        const QJsonArray revs = doc.array();
        auto entries = std::make_shared<QList<TimelineView::Entry>>();
        for (int i = int(revs.size()) - 1; i >= 0; --i) {
            const QJsonObject r = revs[i].toObject();
            QStringList lines{r.value(QStringLiteral("notes")).toString()};
            for (const QJsonValue &c : r.value(QStringLiteral("changes")).toArray()) lines << QStringLiteral("· ") + c.toString();
            entries->append({r.value(QStringLiteral("date")).toString(), tr("revision"), QStringLiteral("REV %1").arg(r.value(QStringLiteral("revision")).toInt()), lines,
                             i == revs.size() - 1 ? kAcid : kBone});
        }
        history_->setEntries(*entries, tr("NO REVISIONS"));
        // then the performance of each revision, and the change from the one before it
        auto perf = std::make_shared<QHash<int, QJsonObject>>();
        for (int i = 0; i < revs.size(); ++i) {
            const int rev = revs[i].toObject().value(QStringLiteral("revision")).toInt();
            py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("analyse"), codename, QStringLiteral("--rev"), QString::number(rev)},
                     [this, rev, request, perf, entries, n = int(revs.size())](const QJsonDocument &d, const QString &) {
                         if (request != historyRequest_ || d.isNull()) return;
                         perf->insert(rev, d.object());
                         if (perf->size() != n) return;
                         for (TimelineView::Entry &e : *entries) {
                             const int r = e.title.mid(4).toInt();
                             const QJsonObject now = perf->value(r), before = perf->value(r - 1);
                             auto num = [](const QJsonObject &o, const char *group, const char *key) {
                                 return o.value(QLatin1String(group)).toObject().value(QLatin1String(key)).toDouble();
                             };
                             auto delta = [&](const QString &label, const char *g, const char *k, double scale, const QString &unit, int prec) {
                                 const double a = num(now, g, k) * scale;
                                 if (before.isEmpty()) return QStringLiteral("%1 %2%3").arg(label, QString::number(a, 'f', prec), unit);
                                 const double b = num(before, g, k) * scale;
                                 return QStringLiteral("%1 %2%4 (%3)").arg(label, QString::number(a, 'f', prec), (a >= b ? QStringLiteral("+") : QString()) + QString::number(a - b, 'f', prec), unit);
                             };
                             e.lines.insert(1, QStringLiteral("▸ ") + QStringList{delta(tr("endurance"), "performance", "endurance_min", 1, QStringLiteral(" min"), 0),
                                                                                  delta(tr("stall"), "performance", "v_stall", 1, QStringLiteral(" m/s"), 1),
                                                                                  delta(tr("margin"), "stability", "static_margin", 100, QStringLiteral("%"), 1),
                                                                                  delta(tr("L/D"), "performance", "ld_max", 1, QString(), 1)}
                                                                          .join(QStringLiteral("   ")));
                         }
                         history_->setEntries(*entries, tr("NO REVISIONS"));
                     });
        }
    });
}
