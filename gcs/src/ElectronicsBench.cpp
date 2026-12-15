#include "ElectronicsBench.h"

#include "LiquidGlass.h"
#include "Paths.h"
#include "Plate.h"
#include "Py.h"
#include "Theme.h"

#include <QComboBox>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontMetrics>
#include <QHBoxLayout>
#include <QHash>
#include <QHeaderView>
#include <QInputDialog>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QResizeEvent>
#include <QScrollArea>
#include <QSet>
#include <QSplitter>
#include <QStackedWidget>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QTextBrowser>
#include <QToolTip>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

using namespace theme;

namespace {

QColor categoryAccent(const QString &cat) {
    if (cat == QStringLiteral("battery")) return QColor(0xE8, 0x5D, 0x5D);
    if (cat == QStringLiteral("power")) return QColor(0xE8, 0xB8, 0x6B);
    if (cat == QStringLiteral("esc")) return QColor(0xF0, 0x8C, 0x4B);
    if (cat == QStringLiteral("motor")) return QColor(0xD9, 0x77, 0x57);
    if (cat == QStringLiteral("fc")) return QColor(0x3B, 0x7B, 0xFF);
    if (cat == QStringLiteral("compute")) return QColor(0x6F, 0xA0, 0xFF);
    if (cat == QStringLiteral("sensor")) return QColor(0x7D, 0xD3, 0xA8);
    if (cat == QStringLiteral("radio")) return QColor(0x5B, 0xC0, 0xEB);
    if (cat == QStringLiteral("camera")) return QColor(0xA7, 0x8B, 0xFA);
    if (cat == QStringLiteral("payload")) return QColor(0xC0, 0x84, 0xFC);
    return QColor(0x9A, 0xA3, 0xB2);
}

QColor wireColor(const QString &kind) {
    if (kind == QStringLiteral("power")) return QColor(0xE8, 0x5D, 0x5D);
    if (kind == QStringLiteral("servo")) return QColor(0xE8, 0xB8, 0x6B);
    if (kind == QStringLiteral("bus")) return QColor(0x3B, 0x7B, 0xFF);
    if (kind == QStringLiteral("rf")) return QColor(0x7D, 0xD3, 0xA8);
    return QColor(0x8C, 0x95, 0xA6);
}

QTableWidget *makeReadOnlyTable(const QStringList &headers) {
    auto *t = new QTableWidget(0, int(headers.size()));
    t->setHorizontalHeaderLabels(headers);
    t->verticalHeader()->hide();
    t->setEditTriggers(QAbstractItemView::NoEditTriggers);
    t->setSelectionBehavior(QAbstractItemView::SelectRows);
    t->setSelectionMode(QAbstractItemView::SingleSelection);
    t->setShowGrid(false);
    t->setAlternatingRowColors(false);
    t->setFont(ui(9.5));
    t->horizontalHeader()->setStretchLastSection(true);
    t->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    return t;
}

QTableWidgetItem *cell(const QString &text, const QColor &fg = QColor(), Qt::Alignment align = Qt::AlignLeft | Qt::AlignVCenter) {
    auto *it = new QTableWidgetItem(text);
    it->setTextAlignment(align);
    if (fg.isValid()) it->setForeground(fg);
    return it;
}

}  // namespace

// ================================================================ SchematicView
class SchematicView : public QWidget {
public:
    explicit SchematicView(QWidget *parent = nullptr) : QWidget(parent) {
        setMouseTracking(true);
        setMinimumSize(620, 380);
    }

    void setDesign(const QJsonObject &doc) {
        nodes_.clear();
        edges_.clear();
        hoverRef_.clear();

        struct ColSpec {
            QString title;
            QStringList cats;
        };
        const QList<ColSpec> cols = {
            {QStringLiteral("POWER & BUS"), {QStringLiteral("battery"), QStringLiteral("power")}},
            {QStringLiteral("PROPULSION"), {QStringLiteral("esc"), QStringLiteral("motor")}},
            {QStringLiteral("CONTROL & COMPUTE"), {QStringLiteral("fc"), QStringLiteral("compute")}},
            {QStringLiteral("SENSORS & SERVOS"),
             {QStringLiteral("sensor"), QStringLiteral("radio"), QStringLiteral("camera"),
              QStringLiteral("payload"), QStringLiteral("servo")}},
        };

        const QJsonArray devs = doc.value(QStringLiteral("devices")).toArray();
        QList<QList<QJsonObject>> grouped(cols.size());
        for (const QJsonValue &v : devs) {
            const QJsonObject d = v.toObject();
            const QString cat = d.value(QStringLiteral("category")).toString();
            int col = int(cols.size()) - 1;
            for (int c = 0; c < cols.size(); ++c) {
                if (cols[c].cats.contains(cat)) {
                    col = c;
                    break;
                }
            }
            grouped[col].append(d);
        }

        colTitles_.clear();
        maxRows_ = 1;
        for (int c = 0; c < cols.size(); ++c) {
            colTitles_.append(cols[c].title);
            maxRows_ = std::max(maxRows_, int(grouped[c].size()));
            for (int r = 0; r < grouped[c].size(); ++r) {
                const QJsonObject &d = grouped[c][r];
                Node n;
                n.col = c;
                n.row = r;
                n.ref = d.value(QStringLiteral("ref")).toString();
                n.name = d.value(QStringLiteral("name")).toString();
                n.spec = d.value(QStringLiteral("spec")).toString();
                n.category = d.value(QStringLiteral("category")).toString();
                n.rail = d.value(QStringLiteral("rail")).toString();
                n.bus = d.value(QStringLiteral("bus")).toString();
                n.connector = d.value(QStringLiteral("connector")).toString();
                n.massG = d.value(QStringLiteral("mass_g")).toDouble();
                n.cruiseW = d.value(QStringLiteral("cruise_w")).toDouble();
                n.peakW = d.value(QStringLiteral("peak_w")).toDouble();
                n.x = d.value(QStringLiteral("x")).toDouble();
                n.y = d.value(QStringLiteral("y")).toDouble();
                n.z = d.value(QStringLiteral("z")).toDouble();
                nodes_.append(n);
            }
        }

        for (const QJsonValue &v : doc.value(QStringLiteral("wires")).toArray()) {
            const QJsonObject w = v.toObject();
            Edge e;
            e.id = w.value(QStringLiteral("id")).toString();
            e.src = w.value(QStringLiteral("src_ref")).toString();
            e.dst = w.value(QStringLiteral("dst_ref")).toString();
            e.net = w.value(QStringLiteral("net")).toString();
            e.kind = w.value(QStringLiteral("kind")).toString();
            e.awg = w.value(QStringLiteral("awg")).toInt();
            e.currentA = w.value(QStringLiteral("current_a")).toDouble();
            edges_.append(e);
        }

        const int totalH = int(48.0 + maxRows_ * (68.0 + 10.0) + 46.0);
        setMinimumSize(620, std::max(360, totalH));
        relayout(std::max(620.0, double(width())));
        update();
    }

    void setActiveAction(const QSet<QString> &refs, const QSet<QString> &wireIds) {
        actionRefs_ = refs;
        actionWires_ = wireIds;
        update();
    }

protected:
    void resizeEvent(QResizeEvent *e) override {
        QWidget::resizeEvent(e);
        relayout(std::max(620.0, double(e->size().width())));
    }

    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        p.fillRect(rect(), QColor(0x11, 0x13, 0x17));

        if (nodes_.isEmpty()) {
            p.setFont(ui(10.5));
            p.setPen(kDim);
            p.drawText(rect(), Qt::AlignCenter, tr("Select a fleet model to generate its wiring schematic."));
            return;
        }

        // Column headers
        p.setFont(ui(8.2, 600));
        p.setPen(kDim);
        for (const auto &ch : colHeaders_) {
            p.drawText(QRectF(ch.second, 14.0, colWidth_, 22.0), Qt::AlignLeft | Qt::AlignVCenter, ch.first);
        }

        // Map ref -> rect and collect peers connected to hovered node
        QHash<QString, QRectF> rects;
        for (const Node &n : nodes_) rects.insert(n.ref, n.rect);

        const bool filterActive = !hoverRef_.isEmpty() || !actionRefs_.isEmpty();
        QSet<QString> hotRefs;
        if (!hoverRef_.isEmpty()) {
            hotRefs.insert(hoverRef_);
            for (const Edge &e : edges_) {
                if (e.src == hoverRef_) hotRefs.insert(e.dst);
                if (e.dst == hoverRef_) hotRefs.insert(e.src);
            }
        } else if (!actionRefs_.isEmpty()) {
            hotRefs = actionRefs_;
        }

        // Draw curved bus wires underneath device cards
        for (const Edge &e : edges_) {
            if (!rects.contains(e.src) || !rects.contains(e.dst)) continue;
            const QRectF a = rects.value(e.src);
            const QRectF b = rects.value(e.dst);
            const bool hot = !hoverRef_.isEmpty()
                ? (e.src == hoverRef_ || e.dst == hoverRef_)
                : (!actionWires_.isEmpty() && actionWires_.contains(e.id));
            const double x1 = b.left() >= a.left() ? a.right() : a.left();
            const double x2 = b.left() >= a.left() ? b.left() : b.right();
            const double y1 = a.center().y();
            const double y2 = b.center().y();
            const double mx = (x1 + x2) * 0.5;
            QPainterPath path;
            path.moveTo(x1, y1);
            if (std::abs(a.left() - b.left()) < 2.0) {
                const double bow = a.right() + 14.0;
                path.cubicTo(bow, y1, bow, y2, a.right(), y2);
            } else {
                path.cubicTo(mx, y1, mx, y2, x2, y2);
            }
            QColor col = wireColor(e.kind);
            const int alphaVal = !filterActive ? 145 : (hot ? 245 : 36);
            col.setAlpha(alphaVal);
            const double widthPx = (e.kind == QStringLiteral("power") ? 2.1 : 1.3) + (hot ? 1.0 : 0.0);
            p.setPen(QPen(col, widthPx, Qt::SolidLine, Qt::RoundCap));
            p.setBrush(Qt::NoBrush);
            p.drawPath(path);
        }

        // Draw device cards (two-line wrapped title + metadata footer)
        const QFont titleFont = ui(8.8, 600);
        const QFont subFont = ui(8.0);
        const QFontMetrics sfm(subFont);
        for (const Node &n : nodes_) {
            const bool isHover = n.ref == hoverRef_;
            const bool isLinked = hotRefs.contains(n.ref);
            const bool dimCard = filterActive && !isLinked;
            const QColor accent = categoryAccent(n.category);

            p.setBrush(isHover ? QColor(0x1E, 0x23, 0x2E) : QColor(0x16, 0x19, 0x20));
            const QColor border = isHover ? accent : (isLinked ? QColor(255, 255, 255, 90) : QColor(0x2B, 0x31, 0x3D));
            p.setPen(QPen(border, isHover ? 1.5 : 1.0));
            p.drawRoundedRect(n.rect, 10.0, 10.0);

            // Category bar
            QColor bar = accent;
            if (dimCard) bar.setAlpha(85);
            p.setPen(Qt::NoPen);
            p.setBrush(bar);
            p.drawRoundedRect(QRectF(n.rect.left() + 1.5, n.rect.top() + 8.0, 3.5, n.rect.height() - 16.0), 1.8, 1.8);

            const double textW = n.rect.width() - 18.0;
            p.setFont(titleFont);
            p.setPen(dimCard ? alpha(kBone, 110) : kBone);
            const QString heading = QStringLiteral("%1 · %2").arg(n.ref, n.name);
            p.drawText(QRectF(n.rect.left() + 11.0, n.rect.top() + 6.0, textW, 36.0),
                       Qt::AlignLeft | Qt::AlignTop | Qt::TextWordWrap, heading);

            p.setFont(subFont);
            p.setPen(dimCard ? alpha(kDim, 100) : kDim);
            const QString sub = sfm.elidedText(
                QStringLiteral("%1 · %2 · %3 g").arg(n.bus, n.rail).arg(n.massG, 0, 'f', 0),
                Qt::ElideRight, int(textW));
            p.drawText(QRectF(n.rect.left() + 11.0, n.rect.bottom() - 21.0, textW, 16.0),
                       Qt::AlignLeft | Qt::AlignVCenter, sub);
        }

        // Bottom legend
        const double ly = height() - 26.0;
        struct Legend { QString label; QColor col; };
        const QList<Legend> items = {
            {tr("VBAT / Power"), wireColor(QStringLiteral("power"))},
            {tr("UART / I2C / CAN / USB"), wireColor(QStringLiteral("bus"))},
            {tr("Servo / PWM"), wireColor(QStringLiteral("servo"))},
            {tr("RF / Sensors"), wireColor(QStringLiteral("rf"))},
        };
        double lx = 16.0;
        p.setFont(ui(8.2));
        for (const Legend &it : items) {
            p.setPen(Qt::NoPen);
            p.setBrush(it.col);
            p.drawRoundedRect(QRectF(lx, ly + 4.0, 9.0, 9.0), 2.5, 2.5);
            lx += 14.0;
            p.setPen(kDim);
            p.drawText(QRectF(lx, ly, 160.0, 18.0), Qt::AlignLeft | Qt::AlignVCenter, it.label);
            lx += QFontMetrics(p.font()).horizontalAdvance(it.label) + 18.0;
        }
    }

    void mouseMoveEvent(QMouseEvent *e) override {
        const QPointF pt = e->position();
        QString hit;
        const Node *hitNode = nullptr;
        for (const Node &n : nodes_) {
            if (n.rect.contains(pt)) {
                hit = n.ref;
                hitNode = &n;
                break;
            }
        }
        if (hit != hoverRef_) {
            hoverRef_ = hit;
            update();
        }
        if (hitNode) {
            const QString tip = QStringLiteral(
                "<b>%1 · %2</b><br>"
                "%3<br>"
                "Rail: %4 · Bus: %5<br>"
                "Power: %6 W cruise / %7 W peak · Mass: %8 g<br>"
                "Connector: %9 · Station: (%10, %11, %12) m")
                .arg(hitNode->ref.toHtmlEscaped(), hitNode->name.toHtmlEscaped(), hitNode->spec.toHtmlEscaped(),
                     hitNode->rail.toHtmlEscaped(), hitNode->bus.toHtmlEscaped())
                .arg(hitNode->cruiseW, 0, 'f', 2)
                .arg(hitNode->peakW, 0, 'f', 1)
                .arg(hitNode->massG, 0, 'f', 1)
                .arg(hitNode->connector.toHtmlEscaped())
                .arg(hitNode->x, 0, 'f', 3)
                .arg(hitNode->y, 0, 'f', 3)
                .arg(hitNode->z, 0, 'f', 3);
            QToolTip::showText(e->globalPosition().toPoint(), tip, this);
        } else {
            QToolTip::hideText();
        }
    }

    void leaveEvent(QEvent *e) override {
        QWidget::leaveEvent(e);
        if (!hoverRef_.isEmpty()) {
            hoverRef_.clear();
            update();
        }
    }

private:
    void relayout(double availW) {
        if (colTitles_.isEmpty()) return;
        const int ncols = int(colTitles_.size());
        const double padX = 16.0;
        const double topY = 44.0;
        const double boxH = 68.0;
        const double gapY = 10.0;
        const double usable = std::max(588.0, availW - 2.0 * padX);
        const double gapX = std::clamp(usable * 0.036, 18.0, 40.0);
        colWidth_ = std::max(134.0, (usable - (ncols - 1) * gapX) / ncols);
        colHeaders_.clear();
        for (int c = 0; c < ncols; ++c) {
            colHeaders_.append({colTitles_[c], padX + c * (colWidth_ + gapX)});
        }
        for (Node &n : nodes_) {
            const double cx = padX + n.col * (colWidth_ + gapX);
            n.rect = QRectF(cx, topY + n.row * (boxH + gapY), colWidth_, boxH);
        }
    }

    struct Node {
        int col = 0, row = 0;
        QString ref, name, spec, category, rail, bus, connector;
        double massG = 0, cruiseW = 0, peakW = 0;
        double x = 0, y = 0, z = 0;
        QRectF rect;
    };
    struct Edge {
        QString id, src, dst, net, kind;
        int awg = 24;
        double currentA = 0;
    };

    QList<Node> nodes_;
    QList<Edge> edges_;
    QStringList colTitles_;
    QList<QPair<QString, double>> colHeaders_;
    double colWidth_ = 160.0;
    int maxRows_ = 1;
    QString hoverRef_;
    QSet<QString> actionRefs_;
    QSet<QString> actionWires_;
};

// ================================================================ ElectronicsBench
ElectronicsBench::ElectronicsBench(QWidget *parent) : QWidget(parent) {
    model_ = new QComboBox;
    model_->setMinimumWidth(110);
    autopilot_ = new QComboBox;
    autopilot_->addItem(tr("ArduPilot"), QStringLiteral("ardupilot"));
    autopilot_->addItem(tr("PX4"), QStringLiteral("px4"));
    redundancy_ = new QComboBox;
    redundancy_->addItem(tr("Auto tier"), QStringLiteral("auto"));
    redundancy_->addItem(tr("Minimal"), QStringLiteral("minimal"));
    redundancy_->addItem(tr("Standard"), QStringLiteral("standard"));
    redundancy_->addItem(tr("Dual redundant"), QStringLiteral("dual"));

    refreshBtn_ = new QPushButton(tr("Regenerate"));
    exportBtn_ = new QPushButton(tr("Export package…"));
    exportBtn_->setProperty("kind", "primary");
    exportBtn_->setToolTip(tr("Write SVG schematic, KiCad .net netlist, CSV BOM, JSON & ArduPilot .param"));

    status_ = new QLabel(tr("Choose a model to generate avionics, power tree, pinout & 3D harness."));
    status_->setObjectName(QStringLiteral("dim"));
    status_->setFont(ui(9.5, 500));

    auto *topBar = new QHBoxLayout;
    topBar->setContentsMargins(0, 0, 0, 0);
    topBar->setSpacing(8);
    auto *mLbl = new QLabel(tr("Model"));
    mLbl->setObjectName(QStringLiteral("dim"));
    topBar->addWidget(mLbl);
    topBar->addWidget(model_);
    topBar->addWidget(autopilot_);
    topBar->addWidget(redundancy_);
    topBar->addWidget(refreshBtn_);
    topBar->addWidget(exportBtn_);
    topBar->addSpacing(8);
    topBar->addWidget(status_, 1);

    schematic_ = new SchematicView;
    auto *scroll = new QScrollArea;
    scroll->setWidget(schematic_);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);

    actionBox_ = new QComboBox;
    actionBox_->addItem(tr("Neutral (0°)"), QStringLiteral("neutral"));
    watchCadBtn_ = new QPushButton(tr("Watch in 3D CAD"));
    watchCadBtn_->setToolTip(tr("Trigger this dynamic function and watch the aircraft surfaces & rotors move in 3D CAD"));
    actionReadout_ = new QLabel(tr("Select a dynamic flight function to trace active pins & wires."));
    actionReadout_->setObjectName(QStringLiteral("dim"));
    actionReadout_->setFont(ui(8.8));
    auto *actRow = new QHBoxLayout;
    actRow->setContentsMargins(0, 4, 0, 0);
    actRow->setSpacing(8);
    auto *actLbl = new QLabel(tr("Test action"));
    actLbl->setObjectName(QStringLiteral("dim"));
    actRow->addWidget(actLbl);
    actRow->addWidget(actionBox_);
    actRow->addWidget(watchCadBtn_);
    actRow->addSpacing(6);
    actRow->addWidget(actionReadout_, 1);

    auto *schemPlate = new Plate(tr("Wiring schematic"));
    schemPlate->setStatus(tr("hover a block to trace nets · test dynamic functions below"));
    schemPlate->body()->addWidget(scroll, 1);
    schemPlate->body()->addLayout(actRow);

    overview_ = new QTextBrowser;
    overview_->setFrameShape(QFrame::NoFrame);
    overview_->viewport()->setAutoFillBackground(false);
    overview_->setOpenLinks(false);
    overview_->setFont(ui(9.5));

    railsTable_ = makeReadOnlyTable({tr("Rail"), tr("V"), tr("Cruise A"), tr("Peak A"), tr("Rated A"), tr("Margin"), tr("Regulator")});
    pinoutTable_ = makeReadOnlyTable({tr("Port"), tr("Protocol"), tr("Target"), tr("ArduPilot Param")});
    wiresTable_ = makeReadOnlyTable({tr("ID"), tr("Net"), tr("Route"), tr("Wire"), tr("Len"), tr("Peak A"), tr("Drop"), tr("Mass")});
    bomTable_ = makeReadOnlyTable({tr("Ref"), tr("Category"), tr("Component"), tr("Spec"), tr("Rail"), tr("Mass"), tr("Connector")});

    auto *overviewPage = new QWidget;
    auto *ovLay = new QVBoxLayout(overviewPage);
    ovLay->setContentsMargins(0, 6, 0, 0);
    ovLay->setSpacing(8);
    ovLay->addWidget(overview_, 3);
    auto *railHdr = new QLabel(tr("Power rails"));
    railHdr->setObjectName(QStringLiteral("dim"));
    railHdr->setFont(ui(9.0, 600));
    ovLay->addWidget(railHdr);
    ovLay->addWidget(railsTable_, 2);

    auto *pinPage = new QWidget;
    auto *pinLay = new QVBoxLayout(pinPage);
    pinLay->setContentsMargins(0, 6, 0, 0);
    pinLay->setSpacing(6);
    reassignBtn_ = new QPushButton(tr("Reassign pin…"));
    reassignBtn_->setToolTip(tr("Reassign the selected device to another FC port (auto-syncs board_pins.h & params)"));
    resetPinsBtn_ = new QPushButton(tr("Reset pins"));
    openHeaderBtn_ = new QPushButton(tr("Open pins.h"));
    openHeaderBtn_->setToolTip(tr("Open the auto-generated bare-metal C header in Code"));
    auto *pinHint = new QLabel(tr("Double-click any row to remap"));
    pinHint->setObjectName(QStringLiteral("dim"));
    pinHint->setFont(ui(8.8));
    auto *pinBar = new QHBoxLayout;
    pinBar->setSpacing(8);
    pinBar->addWidget(reassignBtn_);
    pinBar->addWidget(resetPinsBtn_);
    pinBar->addWidget(openHeaderBtn_);
    pinBar->addSpacing(4);
    pinBar->addWidget(pinHint, 1);
    pinLay->addLayout(pinBar);
    pinLay->addWidget(pinoutTable_, 1);

    auto *detailTabs = new LiquidTabWidget;
    detailTabs->addTab(overviewPage, tr("Power & ERC"));
    detailTabs->addTab(pinPage, tr("Pinout"));
    detailTabs->addTab(wiresTable_, tr("Harness"));
    detailTabs->addTab(bomTable_, tr("BOM"));
    theme::sizeToCurrentPage(detailTabs->findChild<QStackedWidget *>());

    auto *detailPlate = new Plate(tr("Avionics & BOM"));
    detailPlate->body()->addWidget(detailTabs, 1);

    auto *split = new QSplitter;
    split->addWidget(schemPlate);
    split->addWidget(detailPlate);
    split->setSizes({820, 520});
    split->setStretchFactor(0, 3);
    split->setStretchFactor(1, 2);

    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(10);
    lay->addLayout(topBar);
    lay->addWidget(split, 1);

    connect(model_, &QComboBox::currentTextChanged, this, [this](const QString &code) {
        if (!code.isEmpty()) {
            code_ = code;
            load();
        }
    });
    connect(autopilot_, &QComboBox::currentIndexChanged, this, [this](int) { load(); });
    connect(redundancy_, &QComboBox::currentIndexChanged, this, [this](int) { load(); });
    connect(refreshBtn_, &QPushButton::clicked, this, [this]() { load(); });
    connect(exportBtn_, &QPushButton::clicked, this, &ElectronicsBench::exportPackage);
    connect(reassignBtn_, &QPushButton::clicked, this, &ElectronicsBench::editSelectedPin);
    connect(resetPinsBtn_, &QPushButton::clicked, this, &ElectronicsBench::resetPins);
    connect(openHeaderBtn_, &QPushButton::clicked, this, [this]() {
        if (!code_.isEmpty()) emit openCodeFile(generatedDir() + QStringLiteral("/board_pins.h"));
    });
    connect(pinoutTable_, &QTableWidget::cellDoubleClicked, this, [this](int, int) { editSelectedPin(); });
    connect(actionBox_, &QComboBox::currentIndexChanged, this, [this](int) {
        triggerAction(actionBox_->currentData().toString(), false);
    });
    connect(watchCadBtn_, &QPushButton::clicked, this, [this]() {
        triggerAction(actionBox_->currentData().toString(), true);
    });
}

void ElectronicsBench::setModels(const QStringList &codes) {
    const QString keep = code_.isEmpty() ? model_->currentText() : code_;
    model_->blockSignals(true);
    model_->clear();
    for (const QString &c : codes) model_->addItem(c);
    if (!keep.isEmpty() && codes.contains(keep)) model_->setCurrentText(keep);
    else if (!codes.isEmpty()) model_->setCurrentIndex(0);
    model_->blockSignals(false);
    if (!model_->currentText().isEmpty()) {
        code_ = model_->currentText();
        load();
    }
}

void ElectronicsBench::open(const QString &code) {
    const QString up = code.trimmed().toUpper();
    if (up.isEmpty()) return;
    code_ = up;
    model_->blockSignals(true);
    if (model_->findText(up) < 0) model_->addItem(up);
    model_->setCurrentText(up);
    model_->blockSignals(false);
    load();
}

QString ElectronicsBench::generatedDir() const {
    return paths::repoRoot() + QStringLiteral("/out/generated/") + code_;
}

QString ElectronicsBench::pinsFilePath() const {
    return generatedDir() + QStringLiteral("/pins.json");
}

void ElectronicsBench::load() {
    if (code_.isEmpty()) return;
    const int req = ++request_;
    status_->setText(tr("Generating electronics for %1…").arg(code_));
    QStringList args{
        code_,
        QStringLiteral("--fleet"), paths::repoRoot() + QStringLiteral("/fleet"),
        QStringLiteral("--autopilot"), autopilot_->currentData().toString(),
        QStringLiteral("--redundancy"), redundancy_->currentData().toString(),
        QStringLiteral("--sync-code"), generatedDir(),
    };
    const QString pf = pinsFilePath();
    if (QFileInfo::exists(pf)) args << QStringLiteral("--pins-file") << pf;
    py::json(this, QStringLiteral("swarmnet.design.electronics"), args, [this, req](const QJsonDocument &doc, const QString &err) {
        if (req != request_) return;
        if (doc.isNull()) {
            status_->setText(tr("Electronics error: %1").arg(err.section(QLatin1Char('\n'), -1)));
            return;
        }
        applyDesign(doc.object());
    });
}

void ElectronicsBench::applyDesign(const QJsonObject &doc) {
    actions_ = doc.value(QStringLiteral("actions")).toObject();
    const QString prevAct = actionBox_->currentData().toString();
    static const QList<QPair<QString, QString>> kActionLabels = {
        {QStringLiteral("neutral"), tr("Neutral (0°)")},
        {QStringLiteral("roll_left"), tr("Roll left")},
        {QStringLiteral("roll_right"), tr("Roll right")},
        {QStringLiteral("pitch_up"), tr("Pitch up")},
        {QStringLiteral("pitch_down"), tr("Pitch down")},
        {QStringLiteral("yaw_left"), tr("Yaw left")},
        {QStringLiteral("yaw_right"), tr("Yaw right")},
        {QStringLiteral("flaps"), tr("Flaps")},
        {QStringLiteral("hover"), tr("Hover (VTOL)")},
        {QStringLiteral("cruise"), tr("Cruise")},
    };
    actionBox_->blockSignals(true);
    actionBox_->clear();
    for (const auto &it : kActionLabels) {
        if (actions_.contains(it.first)) actionBox_->addItem(it.second, it.first);
    }
    const int idx = actionBox_->findData(prevAct);
    actionBox_->setCurrentIndex(idx >= 0 ? idx : 0);
    actionBox_->blockSignals(false);
    schematic_->setDesign(doc);
    triggerAction(actionBox_->currentData().toString(), false);

    const QJsonObject sm = doc.value(QStringLiteral("summary")).toObject();
    const QJsonObject pk = doc.value(QStringLiteral("pack")).toObject();
    const int errs = sm.value(QStringLiteral("errors")).toInt();
    const int warns = sm.value(QStringLiteral("warnings")).toInt();
    status_->setText(
        tr("%1S %2 Ah %3 (%4 V empty) · Peak %5 A (%6 C) · Harness %7 g · %8 err / %9 warn")
            .arg(pk.value(QStringLiteral("cells")).toInt())
            .arg(pk.value(QStringLiteral("capacity_ah")).toDouble(), 0, 'f', 2)
            .arg(pk.value(QStringLiteral("chemistry")).toString().toUpper())
            .arg(pk.value(QStringLiteral("min_v")).toDouble(), 0, 'f', 1)
            .arg(pk.value(QStringLiteral("peak_current_a")).toDouble(), 0, 'f', 1)
            .arg(pk.value(QStringLiteral("peak_c_rate")).toDouble(), 0, 'f', 1)
            .arg(sm.value(QStringLiteral("harness_mass_g")).toDouble(), 0, 'f', 0)
            .arg(errs)
            .arg(warns));

    // Overview & ERC HTML
    QString html;
    html += QStringLiteral(
                "<style>"
                "table{border-collapse:collapse;width:100%} td{padding:3px 8px 3px 0} "
                ".k{color:%1} .v{color:%2;font-weight:500} "
                ".err{color:%3;font-weight:600} .warn{color:%4;font-weight:600} .ok{color:%5;font-weight:600}"
                "</style>")
                .arg(kDim.name(), kBone.name(), kSignal.name(), kWarn.name(), kAcid.name());
    html += QStringLiteral("<table>");
    auto row = [&](const QString &k, const QString &v) {
        html += QStringLiteral("<tr><td class='k'>%1</td><td class='v'>%2</td></tr>").arg(k.toHtmlEscaped(), v.toHtmlEscaped());
    };
    row(tr("Pack"), QStringLiteral("%1S %2 Ah %3 · %4 V nom / %5 V empty · %6 Wh · %7")
                        .arg(pk.value(QStringLiteral("cells")).toInt())
                        .arg(pk.value(QStringLiteral("capacity_ah")).toDouble(), 0, 'f', 2)
                        .arg(pk.value(QStringLiteral("chemistry")).toString().toUpper())
                        .arg(pk.value(QStringLiteral("nominal_v")).toDouble(), 0, 'f', 1)
                        .arg(pk.value(QStringLiteral("min_v")).toDouble(), 0, 'f', 1)
                        .arg(pk.value(QStringLiteral("wh")).toDouble(), 0, 'f', 1)
                        .arg(pk.value(QStringLiteral("connector")).toString()));
    row(tr("Current"), QStringLiteral("Cruise %1 A · Peak %2 A (%3 C at loaded-empty V)")
                           .arg(pk.value(QStringLiteral("cruise_current_a")).toDouble(), 0, 'f', 1)
                           .arg(pk.value(QStringLiteral("peak_current_a")).toDouble(), 0, 'f', 1)
                           .arg(pk.value(QStringLiteral("peak_c_rate")).toDouble(), 0, 'f', 1));
    row(tr("Avionics"), QStringLiteral("%1 W cruise / %2 W peak · %3 devices · %4 wire runs")
                            .arg(sm.value(QStringLiteral("avionics_cruise_w")).toDouble(), 0, 'f', 1)
                            .arg(sm.value(QStringLiteral("avionics_peak_w")).toDouble(), 0, 'f', 1)
                            .arg(sm.value(QStringLiteral("device_count")).toInt())
                            .arg(sm.value(QStringLiteral("wire_count")).toInt()));
    row(tr("Mass"), QStringLiteral("%1 g electronics (incl. %2 g harness, excl. battery)")
                        .arg(sm.value(QStringLiteral("electronics_mass_g")).toDouble(), 0, 'f', 0)
                        .arg(sm.value(QStringLiteral("harness_mass_g")).toDouble(), 0, 'f', 1));
    html += QStringLiteral("</table><div style='margin-top:10px;color:%1;font-weight:600'>ERC checks</div>").arg(kDim.name());
    for (const QJsonValue &fv : doc.value(QStringLiteral("findings")).toArray()) {
        const QJsonObject f = fv.toObject();
        const QString lvl = f.value(QStringLiteral("level")).toString();
        const QString cls = lvl == QStringLiteral("error") ? QStringLiteral("err")
                          : lvl == QStringLiteral("warning") ? QStringLiteral("warn")
                          : QStringLiteral("ok");
        html += QStringLiteral("<div style='margin:4px 0'><span class='%1'>[%2]</span> <b>%3</b>: %4</div>")
                    .arg(cls, lvl.toUpper().toHtmlEscaped(),
                         f.value(QStringLiteral("code")).toString().toHtmlEscaped(),
                         f.value(QStringLiteral("text")).toString().toHtmlEscaped());
    }
    overview_->setHtml(html);

    // Power rails table
    const QJsonArray rails = doc.value(QStringLiteral("rails")).toArray();
    railsTable_->setRowCount(int(rails.size()));
    for (int i = 0; i < rails.size(); ++i) {
        const QJsonObject r = rails[i].toObject();
        const double margin = r.value(QStringLiteral("headroom_pct")).toDouble();
        const QColor mCol = margin < 15.0 ? kSignal : (margin < 25.0 ? kWarn : kAcid);
        railsTable_->setItem(i, 0, cell(r.value(QStringLiteral("name")).toString(), kBone));
        railsTable_->setItem(i, 1, cell(QString::number(r.value(QStringLiteral("voltage_v")).toDouble(), 'f', 1), kDim, Qt::AlignRight | Qt::AlignVCenter));
        railsTable_->setItem(i, 2, cell(QString::number(r.value(QStringLiteral("cruise_a")).toDouble(), 'f', 2), kBone, Qt::AlignRight | Qt::AlignVCenter));
        railsTable_->setItem(i, 3, cell(QString::number(r.value(QStringLiteral("peak_a")).toDouble(), 'f', 1), kBone, Qt::AlignRight | Qt::AlignVCenter));
        railsTable_->setItem(i, 4, cell(QString::number(r.value(QStringLiteral("rated_a")).toDouble(), 'f', 0), kDim, Qt::AlignRight | Qt::AlignVCenter));
        railsTable_->setItem(i, 5, cell(QStringLiteral("%1%").arg(margin, 0, 'f', 0), mCol, Qt::AlignRight | Qt::AlignVCenter));
        railsTable_->setItem(i, 6, cell(r.value(QStringLiteral("regulator")).toString(), kDim));
    }

    // Pinout table (store target_ref in col 0 UserRole for live pin reassignment)
    const QJsonArray pins = doc.value(QStringLiteral("pinout")).toArray();
    pinoutTable_->setRowCount(int(pins.size()));
    for (int i = 0; i < pins.size(); ++i) {
        const QJsonObject p = pins[i].toObject();
        auto *portItem = cell(p.value(QStringLiteral("port")).toString(), QColor(0x7C, 0xB2, 0xFF));
        portItem->setData(Qt::UserRole, p.value(QStringLiteral("target_ref")).toString());
        pinoutTable_->setItem(i, 0, portItem);
        pinoutTable_->setItem(i, 1, cell(p.value(QStringLiteral("protocol")).toString(), kBone));
        pinoutTable_->setItem(i, 2, cell(QStringLiteral("%1 · %2").arg(p.value(QStringLiteral("target_ref")).toString(), p.value(QStringLiteral("target_name")).toString()), kBone));
        pinoutTable_->setItem(i, 3, cell(p.value(QStringLiteral("ardupilot_param")).toString(), kDim));
    }

    // Wiring harness table
    const QJsonArray wires = doc.value(QStringLiteral("wires")).toArray();
    wiresTable_->setRowCount(int(wires.size()));
    for (int i = 0; i < wires.size(); ++i) {
        const QJsonObject w = wires[i].toObject();
        const double drop = w.value(QStringLiteral("vdrop_pct")).toDouble();
        const QColor dCol = drop > 2.5 ? kWarn : kDim;
        wiresTable_->setItem(i, 0, cell(w.value(QStringLiteral("id")).toString(), kDim));
        wiresTable_->setItem(i, 1, cell(w.value(QStringLiteral("net")).toString(), wireColor(w.value(QStringLiteral("kind")).toString())));
        wiresTable_->setItem(i, 2, cell(QStringLiteral("%1 → %2").arg(w.value(QStringLiteral("src_ref")).toString(), w.value(QStringLiteral("dst_ref")).toString()), kBone));
        wiresTable_->setItem(i, 3, cell(QStringLiteral("%1× %2 AWG").arg(w.value(QStringLiteral("conductors")).toInt()).arg(w.value(QStringLiteral("awg")).toInt()), kBone));
        wiresTable_->setItem(i, 4, cell(QStringLiteral("%1 m").arg(w.value(QStringLiteral("length_m")).toDouble(), 0, 'f', 2), kDim, Qt::AlignRight | Qt::AlignVCenter));
        wiresTable_->setItem(i, 5, cell(QString::number(w.value(QStringLiteral("current_a")).toDouble(), 'f', 1), kBone, Qt::AlignRight | Qt::AlignVCenter));
        wiresTable_->setItem(i, 6, cell(QStringLiteral("%1%").arg(drop, 0, 'f', 1), dCol, Qt::AlignRight | Qt::AlignVCenter));
        wiresTable_->setItem(i, 7, cell(QStringLiteral("%1 g").arg(w.value(QStringLiteral("mass_g")).toDouble(), 0, 'f', 1), kDim, Qt::AlignRight | Qt::AlignVCenter));
    }

    // BOM table
    const QJsonArray bom = doc.value(QStringLiteral("bom")).toArray();
    bomTable_->setRowCount(int(bom.size()));
    for (int i = 0; i < bom.size(); ++i) {
        const QJsonObject b = bom[i].toObject();
        bomTable_->setItem(i, 0, cell(b.value(QStringLiteral("ref")).toString(), categoryAccent(b.value(QStringLiteral("category")).toString())));
        bomTable_->setItem(i, 1, cell(b.value(QStringLiteral("category")).toString(), kDim));
        bomTable_->setItem(i, 2, cell(b.value(QStringLiteral("name")).toString(), kBone));
        bomTable_->setItem(i, 3, cell(b.value(QStringLiteral("spec")).toString(), kDim));
        bomTable_->setItem(i, 4, cell(b.value(QStringLiteral("rail")).toString(), kDim));
        bomTable_->setItem(i, 5, cell(QStringLiteral("%1 g").arg(b.value(QStringLiteral("mass_g")).toDouble(), 0, 'f', 1), kBone, Qt::AlignRight | Qt::AlignVCenter));
        bomTable_->setItem(i, 6, cell(b.value(QStringLiteral("connector")).toString(), kDim));
    }
}

void ElectronicsBench::exportPackage() {
    if (code_.isEmpty()) return;
    const QString defaultDir = paths::repoRoot() + QStringLiteral("/out/electronics/") + code_;
    QDir().mkpath(defaultDir);
    const QString dir = QFileDialog::getExistingDirectory(this, tr("Export electronics package"), defaultDir);
    if (dir.isEmpty()) return;

    QStringList args{
        code_,
        QStringLiteral("--fleet"), paths::repoRoot() + QStringLiteral("/fleet"),
        QStringLiteral("--autopilot"), autopilot_->currentData().toString(),
        QStringLiteral("--redundancy"), redundancy_->currentData().toString(),
        QStringLiteral("--export-dir"), dir,
    };
    const QString pf = pinsFilePath();
    if (QFileInfo::exists(pf)) args << QStringLiteral("--pins-file") << pf;
    status_->setText(tr("Exporting electronics package to %1…").arg(dir));
    py::json(this, QStringLiteral("swarmnet.design.electronics"), args, [this, dir](const QJsonDocument &doc, const QString &err) {
        if (doc.isNull()) {
            QMessageBox::warning(this, tr("Export failed"), err);
            return;
        }
        status_->setText(tr("Exported SVG, KiCad .net, CSV BOM, JSON & .param → %1").arg(dir));
        QMessageBox::information(
            this, tr("Electronics package exported"),
            tr("Saved schematic (.svg), KiCad netlist (.net), BOM (.csv), parameters (.param), and JSON to:\n%1").arg(dir));
    });
}

void ElectronicsBench::triggerAction(const QString &actionKey, bool openCadAfter) {
    const QJsonObject act = actions_.value(actionKey).toObject();
    if (act.isEmpty()) {
        schematic_->setActiveAction({}, {});
        actionReadout_->setText(tr("Select a dynamic flight function to trace active pins & wires."));
        return;
    }
    QSet<QString> refs, wireIds;
    for (const QJsonValue &v : act.value(QStringLiteral("active_refs")).toArray()) refs.insert(v.toString());
    for (const QJsonValue &v : act.value(QStringLiteral("active_nets")).toArray()) wireIds.insert(v.toString());
    schematic_->setActiveAction(refs, wireIds);

    QStringList bits;
    const QJsonObject chs = act.value(QStringLiteral("channels")).toObject();
    for (auto it = chs.begin(); it != chs.end(); ++it) {
        const QJsonObject c = it.value().toObject();
        if (c.value(QStringLiteral("kind")).toString() == QStringLiteral("servo")) {
            const double deg = c.value(QStringLiteral("deg")).toDouble();
            if (std::abs(deg) > 0.1)
                bits << QStringLiteral("%1 %2 %3° (%4 µs)")
                            .arg(it.key(), c.value(QStringLiteral("name")).toString())
                            .arg(deg, 0, 'f', 0)
                            .arg(c.value(QStringLiteral("pwm_us")).toInt());
        } else {
            const double thr = c.value(QStringLiteral("throttle")).toDouble();
            if (thr > 0.01)
                bits << QStringLiteral("%1 %2 %3%").arg(it.key(), c.value(QStringLiteral("motor_ref")).toString()).arg(thr * 100.0, 0, 'f', 0);
        }
    }
    actionReadout_->setText(bits.isEmpty() ? tr("%1 · all surfaces neutral (1500 µs)").arg(actionKey)
                                           : bits.mid(0, 4).join(QStringLiteral(" · ")));
    if (openCadAfter && !code_.isEmpty()) emit actionTriggered(code_, act);
}

void ElectronicsBench::editSelectedPin() {
    if (code_.isEmpty()) return;
    const int row = pinoutTable_->currentRow();
    if (row < 0) return;
    QTableWidgetItem *portItem = pinoutTable_->item(row, 0);
    if (!portItem) return;
    const QString ref = portItem->data(Qt::UserRole).toString();
    const QString curPort = portItem->text();
    if (ref.isEmpty()) return;

    QStringList choices;
    if (curPort.startsWith(QStringLiteral("PWM"))) {
        for (int i = 1; i <= 14; ++i) choices << QStringLiteral("PWM%1").arg(i);
    } else if (curPort.startsWith(QStringLiteral("UART"))) {
        for (int i = 1; i <= 8; ++i) choices << QStringLiteral("UART%1").arg(i);
    } else if (curPort.startsWith(QStringLiteral("CAN"))) {
        choices << QStringLiteral("CAN1") << QStringLiteral("CAN2");
    } else if (curPort.startsWith(QStringLiteral("I2C"))) {
        choices << QStringLiteral("I2C1") << QStringLiteral("I2C2");
    } else {
        choices << curPort;
    }
    int curIdx = std::max(0, int(choices.indexOf(curPort)));
    bool ok = false;
    const QString next = QInputDialog::getItem(this, tr("Reassign %1").arg(ref),
                                               tr("FC port for %1 (updates schematic, params & code):").arg(ref),
                                               choices, curIdx, false, &ok);
    if (!ok || next.isEmpty() || next == curPort) return;

    const QString pf = pinsFilePath();
    QJsonObject overrides;
    QFile rf(pf);
    if (rf.open(QIODevice::ReadOnly)) overrides = QJsonDocument::fromJson(rf.readAll()).object();
    overrides.insert(ref, next);
    QDir().mkpath(QFileInfo(pf).absolutePath());
    QFile wf(pf);
    if (wf.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        wf.write(QJsonDocument(overrides).toJson(QJsonDocument::Indented));
        wf.close();
    }
    emit pinsChanged(code_, pf);
    load();
}

void ElectronicsBench::resetPins() {
    if (code_.isEmpty()) return;
    const QString pf = pinsFilePath();
    if (QFileInfo::exists(pf)) QFile::remove(pf);
    emit pinsChanged(code_, pf);
    load();
}
