#include "RigGraph.hpp"
#include "RigAdjustment.hpp"
#include "RigInspector.hpp"
#include "app/RigPreparation.hpp"
namespace studio {
namespace {
QString q(const J &v) {
    return QString::fromStdString(v.get<string>());
}
QTableWidget *makeTable(QString name, QStringList labels) {
    auto t = new QTableWidget(0, labels.size());
    t->setObjectName(name);
    t->setHorizontalHeaderLabels(labels);
    t->setSelectionBehavior(QAbstractItemView::SelectRows);
    t->setSelectionMode(QAbstractItemView::SingleSelection);
    t->setEditTriggers(QAbstractItemView::NoEditTriggers);
    t->setAlternatingRowColors(true);
    t->verticalHeader()->hide();
    t->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    t->setStyleSheet(
        "QTableWidget{gridline-color:#25394d;selection-background-color:#225e60;selection-color:white}");
    return t;
}
void addRow(QTableWidget *table, QStringList labels) {
    int i = table->rowCount();
    table->insertRow(i);
    for (int j = 0; j < labels.size(); j++) {
        auto item = new QTableWidgetItem(labels[j]);
        item->setToolTip(labels[j]);
        table->setItem(i, j, item);
    }
}
class LinkView final : public QGraphicsView {
  public:
    std::function<void(int, QString)> pick;
    void mousePressEvent(QMouseEvent *e) override {
        auto item = itemAt(e->pos());
        if (item && item->data(0).isValid())
            pick(item->data(0).toInt(), item->data(1).toString());
        else
            QGraphicsView::mousePressEvent(e);
    }
};
} // namespace
RigGraph::RigGraph(QWidget *parent, const QString &folder)
    : QDialog(parent), root(fs::u8path(folder.toStdString())), snapshot(readRig(root)),
      review(snapshot.at("association") == "dataset_pair") {
    resize(1200, 740);
    setWindowTitle("多目外参   /   共视图与初始化");
    auto layout = new QVBoxLayout(this);
    layout->setContentsMargins(18, 16, 18, 16);
    layout->setSpacing(10);
    auto bar = new QHBoxLayout;
    layout->addLayout(bar);
    auto title = new QLabel("相机共视图");
    title->setObjectName("brand");
    bar->addWidget(title);
    bar->addStretch();
    bar->addWidget(new QLabel("参考相机"));
    reference = new QComboBox;
    reference->setObjectName("graphReference");
    for (auto &id : snapshot.at("manifest").at("sensors"))
        reference->addItem(q(id));
    bar->addWidget(reference);
    auto adjust = new QPushButton("全局平差…");
    bar->addWidget(adjust);
    connect(adjust, &QPushButton::clicked, this, [this] {
        if (graph.at("components") != 1) {
            QMessageBox::warning(this, "无法联合求解", "初始化路径已断开，请恢复桥边或补采共视组。");
            return;
        }
        try {
            RigAdjustment(this, QString::fromStdString(root.u8string()),
                          reference->currentText().toStdString(), options)
                .exec();
        } catch (const std::exception &e) {
            QMessageBox::warning(this, "无法读取观测", QString::fromUtf8(e.what()));
        }
    });
    stats = new QLabel;
    stats->setObjectName("graphStats");
    stats->setWordWrap(true);
    stats->setStyleSheet("background:#173442;color:#a0f2df;padding:10px;border-radius:4px");
    layout->addWidget(stats);
    auto body = new QHBoxLayout;
    layout->addLayout(body, 1);
    auto left = new QVBoxLayout;
    body->addLayout(left, 5);
    auto scene = new QGraphicsScene(this);
    auto links = new LinkView;
    view = links;
    view->setScene(scene);
    view->setRenderHint(QPainter::Antialiasing);
    view->setBackgroundBrush(QColor("#0b1624"));
    links->pick = [this](int i, QString id) {
        if (i < 0)
            reference->setCurrentText(id);
        else
            edges->setCurrentCell(i, 0);
    };
    left->addWidget(view, 3);
    left->addWidget(new QLabel("点击节点更换参考   ·   橙色为桥边   ·   青色为树边   ·   蓝色为冗余边"));
    nodes = makeTable("graphNodes", {"相机", "分量根", "初始化路径"});
    nodes->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
    for (int c : {0, 1})
        nodes->horizontalHeader()->setSectionResizeMode(c, QHeaderView::ResizeToContents);
    left->addWidget(nodes, 1);
    auto right = new QVBoxLayout;
    body->addLayout(right, 6);
    right->addWidget(new QLabel("共视证据    /    按同步组计数"));
    edges = makeTable("graphEdges", {"相机 A", "相机 B", "有效组", "离群组", "权重", "连接"});
    right->addWidget(edges, 2);
    auto tools = new QHBoxLayout;
    right->addLayout(tools);
    toggle = new QPushButton;
    toggle->setObjectName("toggleEdge");
    tools->addWidget(toggle);
    tools->addStretch();
    auto restore = new QPushButton("恢复全部初值边");
    tools->addWidget(restore);
    warning = new QLabel;
    warning->setWordWrap(true);
    warning->setStyleSheet("color:#ffc384;padding:5px");
    right->addWidget(warning);
    auto actions = new QHBoxLayout;
    right->addLayout(actions);
    auto photos = new QPushButton("查看共视原图…");
    auto edit = new QPushButton("启停观测…");
    undo = new QPushButton("撤销上次修改");
    undo->setObjectName("graphUndo");
    for (auto b : {photos, edit, undo})
        actions->addWidget(b);
    connect(photos, &QPushButton::clicked, this, [this] { inspectFrames(); });
    connect(edges, &QTableWidget::cellDoubleClicked, this, [this] { inspectFrames(); });
    connect(edit, &QPushButton::clicked, this, [this] { editObservations(); });
    connect(undo, &QPushButton::clicked, this, [this] {
        if (history.empty())
            return;
        options = history.back();
        history.pop_back();
        refresh();
    });
    info = new QPlainTextEdit;
    info->setReadOnly(true);
    right->addWidget(info, 2);
    connect(reference, &QComboBox::currentIndexChanged, this, [this] { refresh(); });
    connect(edges, &QTableWidget::currentCellChanged, this, [this] { inspect(); });
    connect(toggle, &QPushButton::clicked, this, [this] {
        auto &e = graph.at("edges").at(edges->currentRow());
        rig::Pair key = {e.at("from"), e.at("to")};
        history.push_back(options);
        if (!options.ignore.erase(key))
            options.ignore.insert(key);
        refresh();
    });
    connect(restore, &QPushButton::clicked, this, [this] {
        if (!options.ignore.empty())
            history.push_back(options);
        options.ignore.clear();
        refresh();
    });
    refresh();
}
void RigGraph::refresh() {
    undo->setEnabled(!history.empty());
    QSignalBlocker blocker(edges);
    int current = std::max(0, edges->currentRow());
    Job job;
    graph = initializeRig(snapshot, reference->currentText().toStdString(), review, options, job);
    auto count = [&](const char *key) { return graph.at(key).get<int>(); };
    stats->setText(QString("%1    ·    可达 %2 / %3    ·    有效边 %4    ·    唯一同步组 %5    ·    分量 %6  "
                           "  ·    独立环 %7    ·    桥边 %8")
                       .arg(review ? "图集复现，时间同步未知" : "初始化")
                       .arg(count("reachable"))
                       .arg(reference->count())
                       .arg(count("active_edges"))
                       .arg(count("fit_groups"))
                       .arg(count("components"))
                       .arg(count("cycles"))
                       .arg(count("bridges")));
    nodes->setRowCount(0);
    edges->setRowCount(0);
    for (auto &[id, n] : graph.at("nodes").items()) {
        QStringList path;
        for (auto &x : n.at("path"))
            path << q(x);
        addRow(nodes, {QString::fromStdString(id), q(n.at("component_root")),
                       n.at("matrix").is_null() ? "参考不可达" : path.join(" → ")});
    }
    for (auto &e : graph.at("edges")) {
        QString type = e.at("ignored") == true  ? "已忽略"
                       : e.at("valid") == false ? "证据不足"
                       : e.at("bridge") == true ? "桥边"
                       : e.at("tree") == true   ? "树边"
                                                : "冗余";
        addRow(edges, {q(e.at("from")), q(e.at("to")), QString::number(e.at("groups").size()),
                       QString::number(e.at("outliers").size()),
                       QString::number(e.at("weight").get<double>(), 'f', 2), type});
    }
    if (edges->rowCount())
        edges->setCurrentCell(std::min(current, edges->rowCount() - 1), 0);
    inspect();
    draw();
}
void RigGraph::inspectFrames() {
    if (edges->currentRow() < 0)
        return;
    auto &e = graph.at("edges").at(edges->currentRow());
    try {
        RigInspector dlg(this);
        dlg.openRun(QString::fromStdString(root.u8string()));
        dlg.focusPair(q(e.at("from")), q(e.at("to")), q(e.at("evidence").at(0).at("group_id")));
        dlg.exec();
    } catch (const std::exception &err) {
        QMessageBox::warning(this, "原图复核失败", QString::fromUtf8(err.what()));
    }
}
void RigGraph::editObservations() {
    QDialog form(this);
    form.setWindowTitle("拟合观测与影响预览");
    form.resize(650, 250);
    auto layout = new QVBoxLayout(&form);
    auto records = new QComboBox;
    records->setObjectName("observations");
    auto preview = new QLabel;
    preview->setTextFormat(Qt::PlainText);
    preview->setWordWrap(true);
    auto apply = new QPushButton;
    apply->setObjectName("applyObservation");
    for (auto &group : snapshot.at("groups")) {
        if (!review && group.at("split") != "fit")
            continue;
        for (auto &m : group.at("members")) {
            size_t index = m.at("index");
            if (review &&
                snapshot.at("manifest").at("frames").at(index).value("review_partition", "") != "development")
                continue;
            auto &o = snapshot.at("observations").at(index);
            if (o.at("selected").is_null() || (!review && o.at("usable_for_rig") != true))
                continue;
            records->addItem(
                QString("%1   /   %2   ·   %3   ·   %4 点")
                    .arg(q(group.at("group_id")).left(12), q(o.at("sensor_id")), q(o.at("frame_id")))
                    .arg(o.at("points").size()),
                qulonglong(index));
        }
    }
    if (records->count() == 0) {
        QMessageBox::information(this, "观测", "暂无可编辑的拟合观测");
        return;
    }
    layout->addWidget(records);
    layout->addWidget(preview, 1);
    layout->addWidget(apply);
    rig::Options proposed;
    auto recompute = [&] {
        size_t index = records->currentData().toULongLong();
        proposed = options;
        bool restore = proposed.remove.erase(index) > 0;
        if (!restore)
            proposed.remove.insert(index);
        Job token;
        auto next = initializeRig(snapshot, reference->currentText().toStdString(), review, proposed, token);
        auto diff = [&](const char *k) {
            return QString("%1 → %2").arg(graph.at(k).get<int>()).arg(next.at(k).get<int>());
        };
        QStringList impacted;
        for (auto &g : snapshot.at("groups"))
            for (auto &m : g.at("members"))
                if (m.at("index") == index)
                    for (auto &v : g.at("members"))
                        impacted << q(v.at("sensor_id"));
        preview->setText(QString("本组相机 %1\n有效组 %2    ·    有效边 %3    ·    可达相机 %4\n显式移除像素 "
                                 "%5    ·    连通分量 %6\n%7")
                             .arg(impacted.join(", "), diff("fit_groups"), diff("active_edges"),
                                  diff("reachable"), diff("removed_points"), diff("components"),
                                  next.at("components") != 1 ? "警告：初值图断开，全局求解不可用。"
                                                             : "不改写原图或留出观测。可撤销本次修改。"));
        apply->setText(restore ? "恢复此观测" : "停用此观测");
    };
    connect(records, &QComboBox::currentIndexChanged, &form, recompute);
    connect(apply, &QPushButton::clicked, &form, &QDialog::accept);
    recompute();
    if (form.exec() == QDialog::Accepted) {
        history.push_back(options);
        options = proposed;
        refresh();
    }
}
void RigGraph::inspect() {
    int i = edges->currentRow();
    toggle->setEnabled(i >= 0);
    toggle->setText("忽略所选初值边");
    info->clear();
    if (i < 0) {
        warning->setText("暂无可用共视组，请检查配对、板朝向及测量记录。");
        return;
    }
    auto &e = graph.at("edges").at(i);
    if (e.at("ignored") == true)
        toggle->setText("恢复所选初值边");
    warning->setText(e.at("bridge") == true        ? "忽略该边会断开初始化路径。原始观测仍保留。"
                     : graph.at("components") != 1 ? "参考相机无法到达全部节点。禁止跨分量输出变换。"
                                                   : "此处只调整初值路径，保留全部原始观测。");
    QStringList lines;
    if (!e.at("matrix").is_null()) {
        lines << q(e.at("from")) + " → " + q(e.at("to")) + "   /   直接初值，平移单位 m";
        for (auto &row : e.at("matrix")) {
            QStringList cells;
            for (auto &x : row)
                cells << QString::number(x.get<double>(), 'f', 6);
            lines << cells.join("     ");
        }
        lines << QString("旋转偏差中位数 %1°    ·    平移偏差中位数 %2 mm")
                     .arg(e.at("median_angle_rad").get<double>() * 180 / CV_PI, 0, 'f', 3)
                     .arg(e.at("median_distance_m").get<double>() * 1000, 0, 'f', 3);
    }
    lines << "" << "同步组    /    初值权重    /    是否保留";
    for (auto &s : e.at("evidence"))
        lines << q(s.at("group_id")).left(12) + "      " +
                     QString::number(s.at("weight").get<double>(), 'f', 3) + "      " +
                     (s.at("accepted") == true ? "保留" : "离群");
    info->setPlainText(lines.join("\n"));
}
void RigGraph::draw() {
    auto scene = view->scene();
    scene->clear();
    std::map<string, QPointF> points;
    int n = reference->count();
    for (int i = 0; i < n; i++) {
        double angle = 2 * CV_PI * i / n + CV_PI;
        points[reference->itemText(i).toStdString()] = QPointF(148 * cos(angle), 148 * sin(angle));
    }
    int index = 0;
    for (auto &e : graph.at("edges")) {
        auto p = points.at(e.at("from")), q = points.at(e.at("to"));
        bool off = e.at("ignored") == true || e.at("valid") == false;
        QColor color(off                      ? "#586c80"
                     : e.at("bridge") == true ? "#efb36a"
                     : e.at("tree") == true   ? "#45d7ba"
                                              : "#729fe8");
        auto line = scene->addLine(QLineF(p, q), QPen(color, 4, off ? Qt::DashLine : Qt::SolidLine));
        line->setData(0, index);
        auto label = scene->addText(QString("%1 组").arg(e.at("groups").size()));
        label->setDefaultTextColor(color);
        label->setPos((p + q) / 2 - QPointF(label->boundingRect().width() / 2, 30));
        label->setData(0, index++);
    }
    for (auto &[id, p] : points) {
        QString name = QString::fromStdString(id);
        bool ref = name == reference->currentText();
        auto node = scene->addEllipse(-36, -36, 72, 72, QPen(QColor(ref ? "#4af1c6" : "#76a7d6"), 2),
                                      QBrush(QColor(ref ? "#18504c" : "#21384f")));
        node->setPos(p);
        node->setData(0, -1);
        node->setData(1, name);
        auto label = scene->addText(name.left(8));
        label->setDefaultTextColor(Qt::white);
        label->setPos(p - label->boundingRect().center());
        label->setData(0, -1);
        label->setData(1, name);
        label->setToolTip(name);
    }
    scene->setSceneRect(scene->itemsBoundingRect().adjusted(-20, -20, 20, 20));
    view->fitInView(scene->sceneRect(), Qt::KeepAspectRatio);
}
void RigGraph::resizeEvent(QResizeEvent *e) {
    QDialog::resizeEvent(e);
    view->fitInView(view->sceneRect(), Qt::KeepAspectRatio);
}
} // namespace studio
