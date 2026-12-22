#include "gui/MainWindow.hpp"
#include "gui/CaptureDock.hpp"
#include "gui/Timeline.hpp"
#include "gui/LagPlot.hpp"
#include "gui/ViWorkspace.hpp"
#include "gui/PlaneSelector.hpp"
#include "gui/LcWorkspace.hpp"
#include "gui/LiWorkspace.hpp"
#include "gui/LviWorkspace.hpp"
#include "gui/ViReviewer.hpp"
#include "validation/ViChecks.hpp"
#include "time/LagSearch.hpp"
#include "gui/ImuNoise.hpp"
#include "gui/CloudViewer.hpp"
#include "gui/BagImport.hpp"
#include "gui/ImportWizard.hpp"
#include <QtTest>
#include "gui/RigInspector.hpp"
#include "gui/RigWorkspace.hpp"
#include "gui/RigGraph.hpp"
#include "gui/RigAdjustment.hpp"
#include "gui/StereoCheck.hpp"
#include "gui/RigScene.hpp"
#include "app/RigPreparation.hpp"
#include "gui/TransformDialog.hpp"
#include "gui/TargetEditor.hpp"
using namespace studio;

class ImportCheck : public QObject {
    Q_OBJECT
    QString photos = QDir("../../data/sample").absolutePath();
    static void capture(QWidget &w, QString name) {
        QApplication::processEvents();
        w.grab().save("p04-" + name + ".png");
    }
  private slots:
    void initTestCase() {
        QStandardPaths::setTestModeEnabled(true);
#ifdef Q_OS_WIN
        for (auto font : {"msyh.ttc", "msyhbd.ttc"})
            QFontDatabase::addApplicationFont(qEnvironmentVariable("WINDIR") + "/Fonts/" + font);
#endif
    }
    void onlineCapture() {
        MainWindow w;
        QVERIFY(w.findChild<QPushButton *>("openCapture"));
        QTemporaryDir tmp;
        QVERIFY(tmp.isValid());
        auto root = fs::u8path(tmp.path().toStdString());
        QString img = tmp.path() + "/frame.png";
        QImage photo(640, 480, QImage::Format_RGB32);
        photo.fill(QColor("#203552"));
        QPainter painter(&photo);
        for (int i = 0; i < 9; i++)
            for (int j = 0; j < 7; j++)
                painter.fillRect(95 + 50 * i, 65 + 50 * j, 50, 50, (i + j) % 2 ? Qt::white : Qt::black);
        painter.end();
        QVERIFY(photo.save(img));
        writeFile(root / "timing.csv", "sequence,stamp_ns,header_ns,record_ns,source,path\n0,1000000001,"
                                       "1000000001,1000000003,header,frame.png\n");
        auto c = J{{"source", "replay"}, {"id", "cam0"}, {"kind", "image"}, {"clock", "test"}, {"path", "."}};
        writeFile(root / "session.json", J{{"task", "mono"},
                                           {"session", "回放验证"},
                                           {"channels", J::array({c})},
                                           {"coach",
                                            {{"target",
                                              {{"schema_version", 2},
                                               {"board_id", "test"},
                                               {"kind", "checkerboard"},
                                               {"cols", 8},
                                               {"rows", 6},
                                               {"feature_mm", 30},
                                               {"border_mm", 12}}}}}}
                                             .dump());
        CaptureDock d(&w);
        d.show();
        d.load(tmp.path() + "/session.json");
        auto rows = d.findChild<QTableWidget *>("captureChannels");
        QCOMPARE(rows->rowCount(), 1);
        d.start();
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 30000);
        QCOMPARE(rows->item(0, 3)->text(), QString("1"));
        d.start(tmp.path() + "/已录制");
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 30000);
        QVERIFY(QFile::exists(tmp.path() + "/已录制/capture.json"));
        QCOMPARE(rows->item(0, 3)->text(), QString("1"));
        auto dataset = J::parse(bytes(root / fs::u8path("已录制/dataset/dataset.json")));
        QVERIFY(dataset.at("coach").at("selected").at("cam0") == J::array({0}));
        QVERIFY(d.findChild<QLabel *>("coachState")->text().contains("已生成数据集"));
        QVERIFY(!d.findChild<QPushButton *>("captureKeep")->isEnabled());
        capture(d, "capture");
    }
    void jointProjection() {
        MainWindow w;
        auto cfg = qEnvironmentVariable("JOINT_CFG"), dir = qEnvironmentVariable("JOINT_SOLVED");
        if (!QFile::exists(cfg) || !QFile::exists(dir + "/joint.json")) {
            qWarning("BLOCKED_REGRESSION_DATA");
            return;
        }
        LviWorkspace d(&w);
        d.show();
        d.reopen(dir + "/joint.json", cfg);
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 30000);
        QVERIFY(d.review().contains("hits"));
        auto ref = d.review();
        auto matrix = d.report().at("T_I_L");
        auto control = d.findChild<QDoubleSpinBox *>("lviTrial6");
        control->setValue(1.75);
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 30000);
        QVERIFY(d.review().at("manual") == true);
        QVERIFY(d.review().at("hits") != ref.at("hits"));
        d.findChild<QPushButton *>("lviUndo")->click();
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 30000);
        QVERIFY(d.review() == ref);
        d.findChild<QComboBox *>("lviCamera")->setCurrentText("cam2");
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 30000);
        QVERIFY(d.review().at("camera_id") == "cam2");
        d.findChild<QSlider *>("lviFrame")->setValue(141);
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 30000);
        QVERIFY(d.review().at("sequence") == 141);
        capture(d, "joint");
        QVERIFY(d.report().at("T_I_L") == matrix);
        QTemporaryDir temp;
        QVERIFY(temp.isValid());
        d.configure(cfg);
        d.solveTo(temp.path() + "/joint");
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 360000);
        QVERIFY(!d.review().empty());
        QVERIFY(d.report().at("direct_count") == 4);
        QVERIFY(std::abs(d.report().at("camera_ms").get<double>() + 8) < .6);
        auto weak = d.findChild<QPushButton *>("lviWeak");
        QVERIFY(weak && weak->isEnabled());
        weak->click();
        auto view = d.findChild<QDialog *>("weakModes");
        QVERIFY(view && view->isVisible());
        auto selector = view->findChild<QComboBox *>("weakDirection");
        QVERIFY(selector && selector->count() >= 3);
        auto rows = view->findChild<QTableWidget *>("weakComponents");
        QCOMPARE(rows->rowCount(), 15);
        auto before = rows->item(0, 2)->text();
        capture(*view, "weak");
        selector->setCurrentIndex(selector->count() - 1);
        QVERIFY(before != rows->item(0, 2)->text());
        view->close();
        auto pack = d.findChild<QPushButton *>("lviPackage");
        QVERIFY(pack && pack->isEnabled());
        d.packageTo(temp.path() + "/review");
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 60000);
        QFile report(temp.path() + "/review/report.json");
        QVERIFY(report.open(QIODevice::ReadOnly));
        auto result = J::parse(report.readAll().toStdString());
        QCOMPARE(result.at("projections").size(), size_t(4));
        QVERIFY(!result.at("verified").get<bool>());
    }
    void laserInertial() {
        MainWindow w;
        auto cfg = qEnvironmentVariable("L04_CONFIG");
        if (!QFile::exists(cfg)) {
            qWarning("BLOCKED_REAL_DATA");
            return;
        }
        QTemporaryDir temp;
        QVERIFY(temp.isValid());
        LiWorkspace d(&w);
        d.show();
        d.open(cfg);
        auto out = temp.path() + "/result";
        d.solveTo(out);
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 315000);
        QVERIFY(d.report().contains("holdout_ids"));
        auto &r = d.report();
        QVERIFY(r.at("holdout").at("count") > 0);
        auto scan = d.findChild<QSlider *>("liScan");
        auto chart = d.findChild<QComboBox *>("liSignal");
        auto color = d.findChild<QComboBox *>("liColor");
        for (int i = 0; i < 5; i++) {
            chart->setCurrentIndex(i);
            color->setCurrentIndex(i % 3);
            scan->setValue(i * scan->maximum() / 4);
            QApplication::processEvents();
            if (i == 3)
                capture(d, "li");
        }
        d.compare(out);
        QVERIFY(d.findChild<QLabel *>("liStatus")->text().contains("same raw input"));
        LiWorkspace copy(&w);
        copy.open(out + "/li.json");
        QVERIFY(copy.report() == r);
    }
    void lc() {
        MainWindow w;
        QString path = qEnvironmentVariable("C03_PLANES") + "/lc.json";
        if (!QFile::exists(path)) {
            qWarning("BLOCKED_REAL_DATA");
            return;
        }
        QTemporaryDir temp;
        QVERIFY(temp.isValid());
        LcWorkspace d(&w);
        d.show();
        d.open(path);
        auto out = temp.path() + "/result";
        d.solveTo(out);
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 270000);
        QVERIFY(d.report().contains("holdout_ids"));
        QVERIFY(d.report().at("holdout_ids").size() > 5);
        auto table = d.findChild<QTableWidget *>("lcPoses");
        QCOMPARE(table->rowCount(), 41);
        capture(d, "lc");
        auto dir = d.findChild<QComboBox *>("lcDirection");
        auto mat = d.findChild<QLabel *>("lcMatrix");
        auto original = mat->text();
        dir->setCurrentIndex(1);
        QVERIFY(original != mat->text());
        table->selectRow(0);
        table->selectRow(7);
        LcWorkspace copy(&w);
        copy.open(out + "/lc.json");
        QVERIFY(copy.report() == d.report());
        QFile f(out + "/planes.csv");
        QVERIFY(f.open(QIODevice::Append));
        f.write("damage");
        f.close();
        LcWorkspace broken(&w);
        broken.open(out + "/lc.json");
        QVERIFY(broken.report().empty());
    }
    void planes() {
        MainWindow w;
        auto cfg = qEnvironmentVariable("C01_CONFIG");
        if (!QFile::exists(cfg)) {
            qWarning("BLOCKED_REAL_DATA");
            return;
        }
        PlaneSelector d(&w);
        d.show();
        d.open(cfg);
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 110000);
        QVERIFY(d.report().contains("groups"));
        auto list = d.findChild<QListWidget *>("planeGroups");
        auto matches = list->findItems("pose035", Qt::MatchStartsWith);
        QVERIFY(!matches.empty());
        list->setCurrentItem(matches.first());
        int i = list->currentRow();
        auto confirm = d.findChild<QPushButton *>("planeConfirm");
        QVERIFY(confirm->isEnabled());
        confirm->click();
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 15000);
        QVERIFY(d.report().at("groups")[i].at("lidar").at("assisted").get<bool>());
        capture(d, "planes");
        auto view = static_cast<Canvas *>(d.findChild<QGraphicsView *>("planeCloud"));
        view->selectRegion(QRect(455, 455, 90, 90));
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 15000);
        QCOMPARE(d.report().at("groups")[i].at("reason").get<string>(), string("sparse_roi"));
        d.findChild<QPushButton *>("planeReset")->click();
        QTRY_VERIFY_WITH_TIMEOUT(!d.busy(), 15000);
        QVERIFY(!d.report().at("groups")[i].at("lidar").at("assisted").get<bool>());
        QVERIFY(d.report().at("groups")[i].contains("inliers"));
    }
    void viReview() {
        MainWindow w;
        auto first = fs::u8path(qEnvironmentVariable("V05_A").toStdString());
        auto second = fs::u8path(qEnvironmentVariable("V05_B").toStdString());
        if (!fs::exists(first / "vi.json") || !fs::exists(second / "vi.json")) {
            qWarning("BLOCKED_REAL_DATA");
            return;
        }
        auto a = vi::readResult(first);
        auto snapshot = a.dump();
        ViReviewer review(&w, a);
        review.show();
        review.compareWith(vi::readResult(second));
        QVERIFY(review.report().at("independent_recordings").get<bool>());
        review.findChild<QComboBox *>("viReviewCamera")->setCurrentIndex(1);
        review.findChild<QComboBox *>("viReviewSegment")->setCurrentIndex(1);
        review.findChild<QComboBox *>("viReviewSignal")->setCurrentIndex(1);
        review.findChild<QDoubleSpinBox *>("trial4")->setValue(3);
        QVERIFY(review.report().at("manual").get<bool>());
        QVERIFY(review.report().at("rms_px") > review.report().at("baseline_px"));
        capture(review, "vi-review");
        review.findChild<QPushButton *>("viReset")->click();
        QVERIFY(!review.report().at("manual").get<bool>());
        QVERIFY(snapshot == a.dump());
    }
    void vi() {
        MainWindow w;
        ViWorkspace dialog(&w);
        dialog.show();
        dialog.open(qEnvironmentVariable("V03_INPUT"));
        auto solve = dialog.findChild<QPushButton *>("solveVI");
        QVERIFY(solve->isEnabled());
        solve->click();
        QTRY_VERIFY_WITH_TIMEOUT(!dialog.busy(), 300000);
        QVERIFY2(!dialog.report().empty(), qPrintable(dialog.findChild<QLabel *>("viStatus")->text()));
        auto cameras = dialog.findChild<QTableWidget *>("viCameras");
        QCOMPARE(cameras->rowCount(), 2);
        cameras->selectRow(1);
        capture(dialog, "vi");
        auto dest = qEnvironmentVariable("V03_OUTPUT");
        dialog.saveTo(dest);
        ViWorkspace replay(&w);
        replay.open(dest + "/vi.json");
        QCOMPARE(replay.report().at("T_I_R").dump(), dialog.report().at("T_I_R").dump());
    }
    void lag() {
        MainWindow w;
        LagPlot dialog(&w);
        dialog.show();
        QTemporaryDir root;
        QVERIFY(root.isValid());
        QFile f(root.filePath("配对.csv"));
        QVERIFY(f.open(QIODevice::WriteOnly));
        auto wave = LagPlot::example();
        QCOMPARE(f.write(wave), wave.size());
        f.close();
        dialog.analyze(f.fileName());
        auto cursor = dialog.findChild<QDoubleSpinBox *>("lagCursor");
        QTRY_VERIFY_WITH_TIMEOUT(cursor->isEnabled(), 10000);
        QVERIFY(std::abs(cursor->value() - 12) < .2);
        auto chart = dialog.findChild<QWidget *>("lagChart");
        QTest::mouseClick(chart, Qt::LeftButton, {}, QPoint(76 + (chart->width() - 110) / 4, 70));
        QVERIFY(std::abs(cursor->value() + 20) < .2);
        cursor->setValue(7.3);
        QCOMPARE(cursor->value(), 7.3);
        dialog.findChild<QComboBox *>("lagAxis")->setCurrentIndex(1);
        dialog.findChild<QPushButton *>("bestLag")->click();
        QVERIFY(std::abs(cursor->value() - 12) < .2);
        capture(dialog, "lag");
        Job token;
        auto dest = fs::u8path(root.filePath("result").toStdString());
        saveLag(dialog.report(), dest, token);
        LagPlot replay(&w);
        replay.analyze(root.filePath("result/timecheck.json"));
        QTRY_VERIFY_WITH_TIMEOUT(replay.report() == dialog.report(), 5000);
    }
    void bag() {
        MainWindow w;
        BagImport dialog(&w);
        dialog.show();
        QTemporaryDir root;
        QVERIFY(root.isValid());
        dialog.scan({qEnvironmentVariable("D04_BAG")});
        auto topics = dialog.findChild<QTableWidget *>("bagTopics");
        QTRY_COMPARE_WITH_TIMEOUT(topics->rowCount(), 6, 15000);
        for (int i = 0; i < topics->rowCount(); ++i) {
            if (topics->item(i, 0)->text() == "/other")
                QCOMPARE(topics->item(i, 0)->checkState(), Qt::Unchecked);
            if (topics->item(i, 0)->text() == "/gyro")
                topics->item(i, 2)->setText("sensorImu");
        }
        capture(dialog, "bag");
        auto folder = root.filePath("converted");
        dialog.convert(folder);
        auto label = dialog.findChild<QLabel *>("bagStatus");
        QTRY_VERIFY_WITH_TIMEOUT(label->text().contains("124"), 20000);
        QVERIFY(QFileInfo::exists(folder + "/sensorImu/imu.csv"));
        capture(dialog, "bag-read");
    }
    void cloud() {
        auto input = qEnvironmentVariable("D03_REAL");
        if (!QFileInfo::exists(input))
            QSKIP("BLOCKED_REAL_DATA PCL LMS400");
        MainWindow w;
        w.show();
        w.findChild<QPushButton *>("nav3")->click();
        QVERIFY(w.findChild<QPushButton *>("cloudReview")->isVisible());
        QTemporaryDir root;
        QVERIFY(root.isValid());
        CloudViewer dlg(&w);
        dlg.show();
        auto dir = root.filePath("cloud");
        dlg.read(input, dir);
        auto status = dlg.findChild<QLabel *>("cloudStatus");
        auto label = dlg.findChild<QLabel *>("cloudCount");
        QTRY_VERIFY_WITH_TIMEOUT(label->text().contains("460400"), 30000);
        QVERIFY(status->text().contains("静态"));
        auto color = dlg.findChild<QComboBox *>("cloudColor");
        color->setCurrentIndex(1);
        capture(dlg, "cloud");
        auto blocks = dlg.findChild<QComboBox *>("cloudBlocks");
        QCOMPARE(blocks->count(), 30);
        blocks->setCurrentIndex(1);
        QTRY_VERIFY_WITH_TIMEOUT(label->text().contains("16384"), 6000);
        CloudViewer restored(&w);
        restored.show();
        restored.read(dir + "/cloud.json", {});
        QTRY_VERIFY_WITH_TIMEOUT(restored.findChild<QLabel *>("cloudCount")->text().contains("460400"),
                                 10000);
        QVERIFY(openCloud(fs::u8path(dir.toStdString())).at("dynamic_eligible") == false);
    }
    void noise() {
        auto input = qEnvironmentVariable("D01_REAL");
        if (!QFileInfo::exists(input))
            QSKIP("BLOCKED_REAL_DATA TUM VI static2");
        MainWindow w;
        auto file = fs::u8path(input.toStdString());
        Job job;
        auto data =
            std::make_shared<Channels>(analyzeChannels(J::parse(bytes(file)), file.parent_path(), job));
        ImuNoise dlg(&w, data, 0);
        dlg.show();
        auto start = dlg.findChild<QSpinBox *>("noiseBegin");
        start->setValue(300001);
        auto run = dlg.findChild<QPushButton *>("noiseRun");
        run->click();
        auto save = dlg.findChild<QPushButton *>("noiseSave");
        QTRY_VERIFY_WITH_TIMEOUT(save->isEnabled(), 20000);
        auto table = dlg.findChild<QTableWidget *>("noiseAxes");
        QCOMPARE(table->rowCount(), 6);
        QCOMPARE(dlg.report().at("window").at("begin").get<int>(), 300000);
        auto ref = qEnvironmentVariable("D02_COMPARE");
        if (!ref.isEmpty())
            QVERIFY(dlg.report() == J::parse(bytes(fs::u8path(ref.toStdString()))));
        capture(dlg, "noise");
        J old = dlg.report();
        J changed = old;
        changed["sha256"] = "bad";
        QVERIFY_EXCEPTION_THROWN(dlg.load(changed), std::invalid_argument);
        QVERIFY(!save->isEnabled());
        dlg.load(old);
        QTRY_VERIFY_WITH_TIMEOUT(save->isEnabled(), 10000);
        QVERIFY(old == dlg.report());
        table->selectRow(5);
        start->setValue(1);
        QVERIFY(!save->isEnabled());
        run->click();
        QTRY_VERIFY_WITH_TIMEOUT(start->isEnabled(), 10000);
        QVERIFY(!save->isEnabled());
        QCOMPARE(table->rowCount(), 0);
    }
    void timeline() {
        MainWindow w;
        w.show();
        w.findChild<QPushButton *>("nav2")->click();
        QVERIFY(w.findChild<QPushButton *>("timeReview")->isVisible());
        QTemporaryDir dir;
        QVERIFY(dir.isValid());
        QFile file(dir.filePath("imu.csv"));
        QVERIFY(file.open(QIODevice::WriteOnly));
        file.write("t_ms,gx,gy,gz,vx,vy,vz\n");
        for (int i = 0; i < 200; ++i)
            file.write(QByteArray::number(i * 5 + (i >= 80 ? 20 : 0)) + ",0,0," +
                       QByteArray::number(std::sin(i * .1)) + ",0,0,1\n");
        file.close();
        Timeline dlg(&w);
        dlg.show();
        J config = {{"channels", J::array({J{{"path", "imu.csv"}, {"id", "paired"}}})}};
        dlg.analyze(config, dir.path());
        auto table = dlg.findChild<QTableView *>("imuRows");
        QTRY_VERIFY_WITH_TIMEOUT(table->model() && table->model()->rowCount() == 200, 10000);
        dlg.findChild<QPushButton *>("nextEvent")->click();
        QCOMPARE(table->currentIndex().row(), 80);
        QCOMPARE(table->model()->index(80, 0).data().toInt(), 82);
        capture(dlg, "timing");
        if (!qEnvironmentVariableIsEmpty("D01_REAL")) {
            auto input = qEnvironmentVariable("D01_REAL");
            dlg.analyze(J::parse(bytes(fs::u8path(input.toStdString()))), QFileInfo(input).absolutePath());
            QTRY_COMPARE_WITH_TIMEOUT(table->model()->rowCount(), 786430, 30000);
            capture(dlg, "timing-real");
        }
    }
    void pairReview() {
        MainWindow w;
        auto folder = qEnvironmentVariable("M02_RUN");
        QVERIFY(!folder.isEmpty());
        RigGraph graph(&w, folder);
        graph.show();
        auto reference = graph.findChild<QComboBox *>("graphReference");
        auto links = graph.findChild<QTableWidget *>("graphEdges");
        auto toggle = graph.findChild<QPushButton *>("toggleEdge");
        auto stats = graph.findChild<QLabel *>("graphStats");
        QCOMPARE(links->rowCount(), 1);
        reference->setCurrentText("right");
        QVERIFY(stats->text().contains("2 / 2"));
        capture(graph, "graph");
        toggle->click();
        QVERIFY(stats->text().contains("1 / 2"));
        graph.findChild<QPushButton *>("graphUndo")->click();
        QVERIFY(stats->text().contains("2 / 2"));
        graph.close();
        RigAdjustment adjustment(&w, folder, "right", {});
        adjustment.show();
        auto run = adjustment.findChild<QPushButton *>("adjustRig");
        auto publish = adjustment.findChild<QPushButton *>("saveBundle");
        QVERIFY(!publish->isEnabled());
        run->click();
        QTRY_VERIFY_WITH_TIMEOUT(publish->isEnabled(), 15000);
        capture(adjustment, "bundle");
        QTemporaryDir saved;
        QVERIFY(saved.isValid());
        adjustment.save(saved.path() + "/adjusted");
        QFile gui(saved.path() + "/adjusted/bundle.json"), cli(folder + "/../bundle-right/bundle.json");
        QVERIFY(gui.open(QIODevice::ReadOnly) && cli.open(QIODevice::ReadOnly));
        QVERIFY(gui.readAll() == cli.readAll());
        adjustment.close();
        RigAdjustment reopened(&w, folder, "right", {});
        reopened.restore(saved.path() + "/adjusted");
        QVERIFY(reopened.findChild<QPushButton *>("saveBundle")->isEnabled());
        auto snapshot = studio::readRig(fs::u8path(folder.toStdString()));
        auto solution = J::parse(bytes(fs::u8path(saved.path().toStdString()) / "adjusted" / "bundle.json"));
        StereoCheck validation(&w, fs::u8path(folder.toStdString()), snapshot, solution);
        validation.show();
        auto validate = validation.findChild<QPushButton *>("validateStereo");
        auto frames = validation.findChild<QComboBox *>("rectifiedFrame");
        validate->click();
        QTRY_VERIFY_WITH_TIMEOUT(frames->count() >= 6, 30000);
        frames->setCurrentIndex(1);
        capture(validation, "rectification");
        validation.close();
        RigScene scene(&w, solution);
        scene.show();
        scene.findChild<QComboBox *>("sceneRef")->setCurrentIndex(0);
        capture(scene, "scene");
        scene.findChild<QComboBox *>("sceneFrom")->setCurrentIndex(1);
        QVERIFY(!scene.findChild<QPushButton *>("saveTransforms")->isEnabled());
        scene.findChild<QComboBox *>("sceneTo")->setCurrentIndex(0);
        QVERIFY(scene.findChild<QPushButton *>("saveTransforms")->isEnabled());
        RigWorkspace dlg(&w, folder);
        dlg.show();
        auto solve = dlg.findChild<QPushButton *>("solvePair");
        auto direction = dlg.findChild<QPushButton *>("swapPair");
        auto output = dlg.findChild<QPushButton *>("exportPair");
        auto rows = dlg.findChild<QTableWidget *>("evaluation");
        auto title = dlg.findChild<QLabel *>("direction");
        QVERIFY(!output->isEnabled());
        solve->click();
        QTRY_VERIFY_WITH_TIMEOUT(output->isEnabled(), 15000);
        QVERIFY(rows->rowCount() >= 6);
        QVERIFY(title->text().startsWith("left"));
        capture(dlg, "pair");
        direction->click();
        QVERIFY(title->text().startsWith("right"));
        rows->selectRow(3);
        QVERIFY(dlg.findChild<QLabel *>("pairImage")->text().contains("left"));
        QTemporaryDir temp;
        QVERIFY(temp.isValid());
        dlg.save(temp.path() + "/export");
        QFile guiFile(temp.path() + "/export/pair.json");
        QFile cliFile(folder + "/../pair/pair.json");
        QVERIFY(guiFile.open(QIODevice::ReadOnly));
        QVERIFY(cliFile.open(QIODevice::ReadOnly));
        QVERIFY(guiFile.readAll() == cliFile.readAll());
    }
    void rigGroups() {
        MainWindow w;
        auto nav = w.findChild<QPushButton *>("nav1");
        nav->click();
        QVERIFY(!w.findChild<QPushButton *>("rigGroups")->isHidden());
        RigInspector dlg(&w);
        dlg.show();
        QTest::qWait(50);
        auto dir = qEnvironmentVariable("M01_RUN");
        QVERIFY(!dir.isEmpty());
        dlg.openRun(dir);
        auto list = dlg.findChild<QTableWidget *>("rigTable");
        QCOMPARE(list->rowCount(), 34);
        auto right = dlg.findChild<QPlainTextEdit *>("pose1");
        QVERIFY(right->toPlainText().contains("RMS"));
        capture(dlg, "rig");
        list->setCurrentCell(10, 0);
        QVERIFY(right->toPlainText().contains("incomplete_pattern") ||
                right->toPlainText().contains("不完整"));
        list->setCurrentCell(23, 0);
        QVERIFY(right->toPlainText().contains("候选"));
        dlg.findChild<QComboBox *>("camera1")->setCurrentIndex(0);
        QVERIFY(right->toPlainText().contains("left023"));
    }
    void targets() {
        MainWindow w;
        TargetEditor dlg(&w, photos + "/left01.jpg");
        dlg.show();
        QTest::qWait(50);
        auto type = dlg.findChild<QComboBox *>("patternType");
        auto state = dlg.findChild<QLabel *>("boardStatus");
        type->setCurrentIndex(1);
        auto april = dlg.specification();
        QCOMPARE(april.kind, string("aprilgrid"));
        type->setCurrentIndex(2);
        dlg.load(april);
        QVERIFY(april.config() == dlg.specification().config());
        capture(dlg, "target");
        QVERIFY(!dlg.specification().measured);
        QTemporaryDir tmp;
        auto file = tmp.path() + "/board.pdf";
        dlg.writePDF(april, file);
        QFile pdf(file);
        QVERIFY(pdf.open(QIODevice::ReadOnly));
        QVERIFY(pdf.read(5) == "%PDF-");
        QVERIFY_EXCEPTION_THROWN(dlg.writePDF(april, file), std::runtime_error);
        if (!QFile::exists(photos + "/left01.jpg"))
            QSKIP("BLOCKED_REAL_DATA");
        type->setCurrentIndex(0);
        dlg.findChild<QPushButton *>("primary")->click();
        QVERIFY2(state->text().contains("54 个观测点"), qPrintable(state->text()));
        QVERIFY(state->text().contains("禁止用于外参"));
        capture(dlg, "target-photo");
    }
    void transforms() {
        MainWindow w;
        TransformDialog dlg(&w);
        auto input = dlg.findChild<QPlainTextEdit *>("transformInput");
        auto result = dlg.findChild<QPlainTextEdit *>("transformResult");
        auto reference = dlg.findChild<QComboBox *>("referenceFrame");
        auto run = dlg.findChild<QPushButton *>("primary");
        QVERIFY(result->toPlainText().isEmpty());
        input->setPlainText(
            R"({"schema_version":2,"reference_frame":"I","transforms":[{"to":"I","from_id":"C","unit":"mm","translation":[50,0,0],"xyzw":[0,0,0,1]}]})");
        run->click();
        QCOMPARE(reference->count(), 2);
        auto output = [&] { return J::parse(result->toPlainText().toStdString()); };
        QCOMPARE(output()["frames"]["C"]["translation"][0].get<double>(), .05);
        reference->setCurrentText("C");
        QCOMPARE(output()["frames"]["I"]["translation"][0].get<double>(), -.05);
        input->setPlainText("{}");
        run->click();
        QVERIFY(result->toPlainText().isEmpty());
        QVERIFY(w.mono->set.runs.empty());
    }
    void desktop() {
        if (!QFile::exists(photos + "/left01.jpg"))
            QSKIP("BLOCKED_REAL_DATA");
        QTemporaryDir temp;
        QVERIFY(temp.isValid());
        auto root = temp.path() + "/cam2";
        QVERIFY(QDir().mkpath(root));
        auto cli = QCoreApplication::applicationDirPath() + "/calib_cli";
        QProcess p;
        p.start(cli, {"mono", "--images", photos, "--model", "pinhole_radtan", "--board", "9x6",
                      "--square-mm", "30", "--output", temp.path() + "/baseline"});
        QVERIFY(p.waitForFinished(60000));
        QCOMPARE(p.exitCode(), 0);
        auto profile = root + "/profile.json";
        QVERIFY(QFile::copy(temp.path() + "/baseline/pinhole_radtan/result.json", profile));
        for (auto file : QDir(photos).entryList({"*.jpg"}))
            QVERIFY(QFile::copy(photos + "/" + file, root + "/" + file));
        QFile bad(root + "/bad.png");
        QVERIFY(bad.open(QIODevice::WriteOnly));
        bad.write("bad");
        bad.close();
        MainWindow w;
        w.resize(1366, 820);
        w.show();
        auto press = [&](QString id) { w.findChild<QPushButton *>(id)->click(); };
        press("nav0");
        QTest::qWait(100);
        for (auto metric : w.mono->metrics)
            QVERIFY(metric->text().endsWith("—"));
        capture(w, "empty");
        QMimeData mime;
        mime.setUrls({QUrl::fromLocalFile(root)});
        QDragEnterEvent enter({10, 10}, Qt::CopyAction, &mime, Qt::LeftButton, Qt::NoModifier);
        QApplication::sendEvent(&w, &enter);
        QVERIFY(enter.isAccepted());
        QDropEvent drop(QPointF(10, 10), Qt::CopyAction, &mime, Qt::LeftButton, Qt::NoModifier);
        QApplication::sendEvent(&w, &drop);
        QVERIFY(drop.isAccepted());
        QTimer driver;
        int stage = 0, attempts = 0;
        connect(&driver, &QTimer::timeout, &w, [&] {
            auto dlg = dynamic_cast<ImportWizard *>(QApplication::activeModalWidget());
            if (!dlg)
                return;
            if (++attempts > 260) {
                dlg->reject();
                return;
            }
            auto next = dlg->findChild<QPushButton *>("primary");
            if (!next->isEnabled())
                return;
            auto page = dlg->findChild<QStackedWidget *>("importSteps")->currentIndex();
            if (page != stage)
                return;
            if (page == 1) {
                auto table = dlg->findChild<QTableWidget *>("mapping");
                if (table->rowCount() != 2 || dlg->findChild<QTableWidget *>("details")->rowCount() != 15) {
                    dlg->reject();
                    return;
                }
                for (int i = 0; i < 2; i++)
                    table->item(i, 3)->setText("front");
                dlg->grab().save("p04-mapping.png");
            }
            ++stage;
            next->click();
        });
        driver.start(50);
        QTRY_COMPARE_WITH_TIMEOUT(w.mono->request.frames.size(), size_t(13), 20000);
        driver.stop();
        QCOMPARE(stage, 4);
        QVERIFY(w.mono->catalog.at("active_channel") == "front");
        QVERIFY(w.mono->set.runs.empty());
        for (auto &f : w.mono->request.frames)
            QCOMPARE(f.uv.size(), size_t(54));
        QVERIFY(w.mono->sequence->text().contains("front"));
        capture(w, "mono");
        auto before = key(w.mono->request);
        w.mono->edit(2);
        QVERIFY(key(w.mono->request) != before);
        w.mono->undoBtn->click();
        QVERIFY(key(w.mono->request) == before);
        w.mono->redoBtn->click();
        QVERIFY(key(w.mono->request) != before);
        w.mono->undoBtn->click();
        auto file = fs::u8path((temp.path() + "/project.json").toStdString());
        w.mono->save(file);
        w.mono->replaceInput({}, {});
        w.mono->open(file);
        QVERIFY(w.mono->catalog.at("active_channel") == "front");
        for (QString id : {"nav1", "nav2", "nav3", "lvi0", "lvi1", "lvi2", "lvi3"}) {
            press(id);
            QCOMPARE(w.findChild<QListWidget *>("records")->count(), 15);
        }
        w.findChild<QListWidget *>("records")->setCurrentRow(2);
        capture(w, "lvi");
        press("nav0");
        QTimer::singleShot(50, &w, [] {
            auto dlg = dynamic_cast<ImportWizard *>(QApplication::activeModalWidget());
            if (!dlg)
                return;
            dlg->findChild<QPushButton *>("primary")->click();
            dlg->reject();
        });
        w.importData({photos});
        QVERIFY(key(w.mono->request) == before);
        QVERIFY(w.mono->catalog.at("active_channel") == "front");
        QTimer::singleShot(50, &w, [] {
            auto dlg = dynamic_cast<QDialog *>(QApplication::activeModalWidget());
            if (!dlg)
                return;
            dlg->findChild<QCheckBox *>()->click();
            dlg->findChild<QPushButton *>()->click();
            if (dlg->isVisible())
                dlg->reject();
        });
        press("profiles");
        QVERIFY(w.mono->advanced->isChecked());
        QVERIFY(w.mono->manualCamera().at("parameters").at("fx") > 0);
        QVERIFY(w.mono->set.runs.empty());
    }
    void video() {
        if (!QFile::exists(photos + "/left01.jpg"))
            QSKIP("BLOCKED_REAL_DATA");
        if (QStandardPaths::findExecutable("ffmpeg").isEmpty() ||
            QStandardPaths::findExecutable("ffprobe").isEmpty())
            QSKIP("NO_FFMPEG");
        QTemporaryDir tmp;
        auto file = tmp.path() + "/片段.avi";
        QCOMPARE(
            QProcess::execute("ffmpeg", {"-v", "error", "-framerate", "5", "-start_number", "1", "-i",
                                         photos + "/left%02d.jpg", "-frames:v", "3", "-c:v", "mjpeg", file}),
            0);
        Job job;
        auto catalog = scanInputs({fs::u8path(file.toStdString())}, job);
        extractVideo(catalog, tmp.path(), job);
        auto &files = catalog.at("files");
        QVERIFY2(files.size() == 4, files.dump().c_str());
        for (int i = 0; i < 3; i++) {
            auto &r = files.at(i + 1);
            QVERIFY(r.at("stamp_ns").is_null());
            QVERIFY(r.at("time_source") == "presentation");
            QVERIFY(std::abs(std::stod(r.at("pts_seconds").get<string>()) - i * .2) < 1e-6);
        }
    }
};
QTEST_MAIN(ImportCheck)
#include "P04_Import.moc"
