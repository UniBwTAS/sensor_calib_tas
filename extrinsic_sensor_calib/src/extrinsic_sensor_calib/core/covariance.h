/*
 * Copyright (c) 2026, Perception for Autonomous Driving Lab,
 * Institute for Autonomous Driving, Universität der Bundeswehr München
 * All rights reserved.
 *
 * Author: Bianca Forkel
 *
 * This file is part of the sensor_calib_tas package.
 * Licensed under the BSD 3-Clause License.
 * See the LICENSE file in the project root for full license information.
 */

#pragma once

#include <map>

#include <ceres/ceres.h>
#include <Eigen/Core>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

// Linearized covariance (J^T J)^-1 via the normal equations: evaluate the full
// tangent-space Jacobian, factorize the Jacobi-scaled J^T J once with a sparse
// Cholesky, and back-solve per requested block. Same estimate as ceres::Covariance,
// orders of magnitude faster than its rank-revealing sparse QR on large problems.
class NormalEquationsCovariance
{
  public:
    bool compute(ceres::Problem& problem) noexcept;
    bool getBlockInTangentSpace(const double* parameter_block_1,
                                const double* parameter_block_2,
                                double* covariance_block) noexcept;

  private:
    struct BlockLayout
    {
        int tangent_offset{0};
        int tangent_size{0};
    };

    std::map<const double*, BlockLayout> layout_;
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> ldlt_;
    Eigen::VectorXd scale_inv_;
    int tangent_dim_{0};
};
