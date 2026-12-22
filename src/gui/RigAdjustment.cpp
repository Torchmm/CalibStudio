#include "RigAdjustment.hpp"
#include "StereoCheck.hpp"
#include "RigScene.hpp"
#include "export/RigIO.hpp"
#include "app/RigPreparation.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
struct Completion {
    J result;
    QString error;
};
QTableWidget *grid(QStringList columns) {
    auto w = new QTableWidget(0, columns.size());
    w->setHorizontalHeaderLabels(columns);
    w->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    w->verticalHeader()->hide();
    w->setSelectionBehavior(QAbstractItemView::SelectRows);
    w->setEditTriggers(QAbstractItemView::NoEditTriggers);
    w->setAlternatingRowColors(true);
    w->setStyleSheet(
        "QTableWidget{gridline-color:#25394d;selection-background-color:#225e60;selection-color:white}");
    return w;
}
QString text(const J &v) {
    return QString::fromStdString(v.get<string>());
}
QString num(const J &v, int places = 4) {
    return QString::number(v.get<double>(), 'f', places);
}
void appendRow(QTableWidget *table, QStringList row) {
    int i = table->rowCount();
    table->insertRow(i);
    for (int j = 0; j < row.size(); j++) {
        auto item = new QTableWidgetItem(row[j]);
        item->setToolTip(row[j]);
        table->setItem(i, j, item);
    }
}
} // namespace
RigAdjustment::RigAdjustment(QWidget *p, const QString &folder, string reference, rig::Options opts)
    : QDialog(p), root(fs::u8path(folder.toStdString())), ref(std::move(reference)),
      selection(std::move(opts)), snapshot(readRig(root)) {
    setWindowTitle("多目外参   /   全局平差");
    resize(1220, 760);
    auto layout = new QVBoxLayout(this);
    layout->setSpacing(12);
    layout->setContentsMargins(18, 16, 18, 16);
    auto header = new QHBoxLayout;
    layout->addLayout(header);
    auto title = new QLabel("全局平差     /     参考相机  " + QString::fromStdString(ref));
    title->setTextFormat(Qt::PlainText);
    title->setObjectName("brand");
    header->addWidget(title);
    header->addStretch();
    load = new QPushButton("载入独立内参先验…");
    run = new QPushButton("联合求解");
    run->setObjectName("adjustRig");
    run->setStyleSheet("background:#16675f;color:white;padding:8px 16px;border-radius:4px");
    output = new QPushButton("导出平差结果…");
    output->setObjectName("saveBundle");
    output->setEnabled(false);
    validate = new QPushButton("双目校正与复核…");
    validate->setEnabled(false);
    connect(validate, &QPushButton::clicked, this,
            [this] { StereoCheck(this, root, snapshot, result).exec(); });
    scene = new QPushButton("机架与导出…");
    connect(scene, &QPushButton::clicked, this, [this] { RigScene(this, result).exec(); });
    scene->setEnabled(false);
    auto reopen = new QPushButton("重开…");
    connect(reopen, &QPushButton::clicked, this, [this] {
        if (job)
            return;
        auto file =
            QFileDialog::getOpenFileName(this, "打开同一观测快照的平差结果", {}, "结果 (bundle.json)");
        if (file.isEmpty())
            return;
        try {
            restore(QFileInfo(file).absolutePath());
        } catch (const std::exception &e) {
            QMessageBox::warning(this, "读取失败", QString::fromUtf8(e.what()));
        }
    });
    for (auto b : {reopen, load, run, validate, scene, output})
        header->addWidget(b);
    if (snapshot.at("association") == "dataset_pair") {
        auto note = new QLabel("图集复现   /   时间同步和物理尺度未经核验，仅供算法复查。");
        note->setStyleSheet("color:#ffcb86;background:#372e29;padding:9px;border-radius:4px");
        layout->addWidget(note);
    }
    status = new QLabel("默认固定所有内参。可载入带来源与标准差的先验文件，仅释放所列参数。");
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    status->setStyleSheet("background:#173442;color:#a0f2df;padding:10px;border-radius:4px");
    layout->addWidget(status);
    auto body = new QHBoxLayout;
    layout->addLayout(body, 1);
    auto left = new QVBoxLayout;
    body->addLayout(left, 6);
    left->addWidget(new QLabel("原始像素残差    /    点数按每次相机观测计一次"));
    table = grid({"同步组", "相机", "帧", "点数", "降权点", "RMS (px)"});
    left->addWidget(table);
    auto right = new QVBoxLayout;
    body->addLayout(right, 5);
    right->addWidget(new QLabel("相机坐标 → 参考坐标    /    平移单位 m"));
    poses = new QPlainTextEdit;
    poses->setReadOnly(true);
    poses->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    right->addWidget(poses, 1);
    right->addWidget(new QLabel("最弱方向    /    外参按参考 → 相机参数化，向量符号任意"));
    modes = grid({"变量", "尺度", "仅数据", "加入先验"});
    right->addWidget(modes, 1);
    connect(run, &QPushButton::clicked, this, [this] { start(); });
    connect(this, &QDialog::finished, this, [this] {
        if (job)
            job->cancel = true;
    });
    connect(load, &QPushButton::clicked, this, [this] {
        if (priors.empty()) {
            auto file = QFileDialog::getOpenFileName(this, "内参先验", {}, "JSON (*.json)");
            if (file.isEmpty())
                return;
            try {
                auto spec = J::parse(bytes(fs::u8path(file.toStdString())));
                rig::require(spec.is_object() && !spec.empty(), "expected sensor priors");
                priors = std::move(spec);
            } catch (const std::exception &e) {
                QMessageBox::warning(this, "读取失败", QString::fromUtf8(e.what()));
                return;
            }
        } else
            priors = J::object();
        load->setText(priors.empty() ? "载入独立内参先验…" : "清除先验并锁定内参");
        result = nullptr;
        display();
        status->setText(priors.empty() ? "所有内参已锁定"
                                       : "待复核的先验   " + QString::fromStdString(priors.dump()));
    });
    connect(output, &QPushButton::clicked, this, [this] {
        auto file =
            QFileDialog::getSaveFileName(this, "输入新目录名，保存 bundle.json",
                                         QString::fromStdString((root.parent_path() / "bundle").u8string()));
        if (file.isEmpty())
            return;
        try {
            save(file);
            QMessageBox::information(this, "已导出", file + "/bundle.json");
        } catch (const std::exception &e) {
            QMessageBox::warning(this, "导出失败", QString::fromUtf8(e.what()));
        }
    });
}
void RigAdjustment::restore(const QString &directory) {
    auto data = readBundle(fs::u8path(directory.toStdString()), snapshot);
    rig::require(data.at("reference") == ref, "请先在共视图中切换到结果的原始参考相机");
    rig::Options restored;
    auto &graph = data.at("initialization");
    for (auto &edge : graph.at("edges"))
        if (edge.at("ignored") == true)
            restored.ignore.emplace(edge.at("from").get<string>(), edge.at("to").get<string>());
    for (auto &o : graph.at("excluded"))
        if (o.at("reason") == "disabled")
            restored.remove.insert(o.at("index").get<size_t>());
    selection = std::move(restored);
    priors = data.at("solver").at("prior_sigma");
    load->setText(priors.empty() ? "载入独立内参先验…" : "清除先验并锁定内参");
    result = std::move(data);
    display();
}
void RigAdjustment::save(const QString &path) {
    Job publishing;
    saveRig(result, fs::u8path(path.toStdString()), publishing);
}
void RigAdjustment::start() {
    if (job) {
        job->cancel = true;
        status->setText("正在取消…");
        return;
    }
    job = std::make_shared<Job>();
    result = nullptr;
    display();
    run->setText("取消");
    load->setEnabled(false);
    status->setText("正在优化各相机变换与同步组板姿态…");
    auto watcher = new QFutureWatcher<Completion>(this);
    connect(watcher, &QFutureWatcher<Completion>::finished, this, [this, watcher] {
        auto solved = watcher->result();
        watcher->deleteLater();
        job.reset();
        load->setEnabled(true);
        run->setText("联合求解");
        if (!solved.error.isEmpty()) {
            status->setText(solved.error);
            return;
        }
        result = std::move(solved.result);
        display();
    });
    watcher->setFuture(
        QtConcurrent::run([token = job, rig = snapshot, ref = ref, opt = selection, priors = priors] {
            try {
                return Completion{
                    solveRig(rig, ref, rig.at("association") == "dataset_pair", opt, priors, *token), {}};
            } catch (const Cancelled &) {
                return Completion{nullptr, "已取消"};
            } catch (const std::exception &e) {
                return Completion{nullptr, QString::fromUtf8(e.what())};
            }
        }));
}
void RigAdjustment::display() {
    table->setRowCount(0);
    modes->setRowCount(0);
    poses->clear();
    output->setEnabled(!result.is_null());
    validate->setEnabled(!result.is_null());
    scene->setEnabled(!result.is_null());
    if (result.is_null())
        return;
    auto &data = result.at("data_information"), &post = result.at("posterior_information");
    int n = data.at("dimension");
    status->setText(QString("%1    ·    %2 个板姿态    ·    %3 个像素点    ·    RMS %4 px    ·    数据秩 %5 "
                            "/ %6    ·    含先验秩 %7 / %6    ·    %8")
                        .arg(priors.empty() ? "锁定内参" : "部分内参释放")
                        .arg(result.at("boards").size())
                        .arg(result.at("pixels").get<int>())
                        .arg(num(result.at("rms_px")))
                        .arg(data.at("rank").get<int>())
                        .arg(n)
                        .arg(post.at("rank").get<int>())
                        .arg(result.at("rank_deficient") == true ? "数据秩亏，需补采" : "待独立验证"));
    for (auto &board : result.at("boards"))
        for (auto &[id, v] : board.at("views").items())
            appendRow(table, {text(board.at("group_id")), QString::fromStdString(id), text(v.at("frame_id")),
                              QString::number(v.at("residuals_px").size()),
                              QString::number(v.at("downweighted").get<int>()), num(v.at("rms_px"))});
    QStringList lines;
    for (auto &[id, m] : result.at("poses").items()) {
        lines << QString::fromStdString(id) + "   ·   " + text(result.at("profiles").at(id).at("model"));
        for (auto &row : m) {
            QStringList cells;
            for (auto &x : row)
                cells << num(x, 6).rightJustified(10);
            lines << cells.join("   ");
        }
        lines << "";
    }
    poses->setPlainText(lines.join("\n"));
    for (int i = 0; i < n; i++)
        appendRow(modes, {text(data.at("order").at(i)), num(data.at("scales").at(i), 2),
                          num(data.at("weakest").at(i)), num(post.at("weakest").at(i))});
}
} // namespace studio
