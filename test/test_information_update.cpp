#include <gtest/gtest.h>

#include "IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp"

#include <random>

namespace {

template <int StateDof>
void CheckEquivalentUpdate(int measurement_rows) {
    std::mt19937 random(0x1F0A110U + static_cast<unsigned int>(measurement_rows));
    std::normal_distribution<double> distribution(0.0, 1.0);

    Eigen::Matrix<double, StateDof, StateDof> seed;
    for (int row = 0; row < StateDof; ++row) {
        for (int column = 0; column < StateDof; ++column) {
            seed(row, column) = distribution(random);
        }
    }
    Eigen::Matrix<double, StateDof, StateDof> prior =
        seed * seed.transpose() +
        0.5 * Eigen::Matrix<double, StateDof, StateDof>::Identity();
    Eigen::MatrixXd h(measurement_rows, 12);
    Eigen::VectorXd z(measurement_rows);
    for (int row = 0; row < measurement_rows; ++row) {
        z(row) = distribution(random);
        for (int column = 0; column < 12; ++column) {
            h(row, column) = distribution(random);
        }
    }
    constexpr double noise = 0.01;

    Eigen::Matrix<double, StateDof, 1> reference_increment;
    Eigen::Matrix<double, StateDof, StateDof> reference_posterior;
    if (StateDof > measurement_rows) {
        const Eigen::Matrix<double, StateDof, Eigen::Dynamic> pht =
            prior.template block<StateDof, 12>(0, 0) * h.transpose();
        Eigen::MatrixXd hpht = h * pht.topRows(12);
        hpht.diagonal().array() += noise;
        const Eigen::Matrix<double, StateDof, Eigen::Dynamic> gain = pht * hpht.inverse();
        reference_increment = gain * z;
        reference_posterior =
            prior - gain * h * prior.template block<12, StateDof>(0, 0);
    } else {
        Eigen::Matrix<double, StateDof, StateDof> posterior_information = prior.inverse();
        posterior_information.template block<12, 12>(0, 0) +=
            noise * h.transpose() * h;
        const Eigen::Matrix<double, StateDof, StateDof> temporary_posterior =
            posterior_information.inverse();
        const Eigen::Matrix<double, StateDof, Eigen::Dynamic> gain =
            temporary_posterior.template block<StateDof, 12>(0, 0) *
            h.transpose() * noise;
        reference_increment = gain * z;
        reference_posterior =
            prior - gain * h * prior.template block<12, StateDof>(0, 0);
    }

    Eigen::Matrix<double, StateDof, 1> information_increment;
    Eigen::Matrix<double, StateDof, StateDof> information_posterior;
    ASSERT_TRUE((esekfom::ComputeBatchInformationUpdate<double, StateDof>(
        prior, h.transpose() * h, h.transpose() * z, measurement_rows, noise,
        information_increment, information_posterior)));
    EXPECT_TRUE(information_increment.isApprox(reference_increment, 2e-9));
    EXPECT_TRUE(information_posterior.isApprox(reference_posterior, 2e-9));
}

TEST(BatchInformationUpdate, MatchesMeasurementSpaceBranch) {
    CheckEquivalentUpdate<30>(8);
    CheckEquivalentUpdate<24>(12);
}

TEST(BatchInformationUpdate, MatchesHistoricalInformationBranch) {
    CheckEquivalentUpdate<30>(30);
    CheckEquivalentUpdate<24>(24);
    CheckEquivalentUpdate<30>(64);
    CheckEquivalentUpdate<24>(48);
}

TEST(BatchInformationUpdate, RejectsInvalidInput) {
    Eigen::Matrix<double, 30, 30> prior = Eigen::Matrix<double, 30, 30>::Identity();
    Eigen::Matrix<double, 12, 12> hth = Eigen::Matrix<double, 12, 12>::Identity();
    Eigen::Matrix<double, 12, 1> htz = Eigen::Matrix<double, 12, 1>::Ones();
    Eigen::Matrix<double, 30, 1> increment;
    Eigen::Matrix<double, 30, 30> posterior;
    EXPECT_FALSE((esekfom::ComputeBatchInformationUpdate<double, 30>(
        prior, hth, htz, 0, 0.01, increment, posterior)));
    EXPECT_FALSE((esekfom::ComputeBatchInformationUpdate<double, 30>(
        prior, hth, htz, 10, 0.0, increment, posterior)));
}

}  // namespace
