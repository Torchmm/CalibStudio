#include "../Fixtures.hpp"
#include <ceres/jet.h>
TEST(T02, Projection) {
    for (int m = 0; m < 4; m++) {
        auto k = truth(m);
        std::ifstream in(fixtures(models[m]) / "projection.csv");
        string s;
        getline(in, s);
        int n = 0, bad = 0;
        double mx = 0, ma = 0;
        while (getline(in, s)) {
            auto t = fields(s);
            V v(stod(t[0]), stod(t[1]), stod(t[2]));
            P p;
            n++;
            ASSERT_EQ(k.project(v, p), stoi(t[3]));
            if (t[3] == "0")
                continue;
            EXPECT_NEAR(p.x, stod(t[4]), 1e-7);
            EXPECT_NEAR(p.y, stod(t[5]), 1e-7);
            EXPECT_EQ((p.x >= 0 && p.y >= 0 && p.x < 1280 && p.y < 800), stoi(t[6]));
            if (m < 2) {
                vector<P> a;
                vector<cv::Point3d> obj = {cv::Point3d(v)};
                if (!m)
                    cv::projectPoints(obj, V(), V(), k.K(), k.D(), a);
                else
                    cv::fisheye::projectPoints(obj, a, V(), V(), k.K(), k.D());
                EXPECT_LT(norm(p - a[0]), 1e-7);
            }
            if (norm(v) < .5 || abs(v[2]) < .1)
                continue;
            using T = ceres::Jet<double, 12>;
            T xyz[3], c[9], uv[2];
            for (int i = 0; i < 3; i++)
                xyz[i] = T(v[i], i);
            for (int i = 0; i < k.count(); i++)
                c[i] = T(k.a[i], 3 + i);
            ASSERT_TRUE(proj(m, c, xyz, uv));
            for (int i = 0; i < 3 + k.count(); i++) {
                double h = 1e-7;
                auto a = k, b = k;
                auto x = v, y = v;
                if (i < 3) {
                    x[i] += h;
                    y[i] -= h;
                } else {
                    a.a[i - 3] += h;
                    b.a[i - 3] -= h;
                }
                P u, w;
                ASSERT_TRUE(a.project(x, u) && b.project(y, w));
                P d = (u - w) * (.5 / h);
                for (int j : {0, 1}) {
                    double r = j ? d.y : d.x;
                    EXPECT_NEAR(uv[j].v[i], r, 1e-6 + 1e-5 * abs(r));
                }
            }
        }
        EXPECT_EQ(n, 9);
        for (int y = 0; y < 800; y += 10)
            for (int x = 0; x < 1280; x += 10) {
                P p(x, y), q;
                V v, r;
                if (!k.ray(p, v)) {
                    bad++;
                    continue;
                }
                ASSERT_TRUE(k.project(v, q) && k.ray(q, r));
                mx = std::max(mx, norm(q - p));
                ma = std::max(ma, atan2(norm(r.cross(v)), v.dot(r)));
            }
        std::cout << models[m] << " invalid " << bad << "/10240 max " << mx << " angle " << ma << std::endl;
        EXPECT_LT(bad, 5000);
        EXPECT_LT(mx, 1e-4);
        EXPECT_LT(ma, 1e-6);
        V v;
        EXPECT_FALSE(k.ray({1e20, 1e20}, v));
    }
}
