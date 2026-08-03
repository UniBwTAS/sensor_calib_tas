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

#include "covariance.h"

#include <vector>

bool NormalEquationsCovariance::compute(ceres::Problem& problem) noexcept
{
    std::vector<double*> parameter_blocks;
    problem.GetParameterBlocks(&parameter_blocks);
    std::vector<double*> free_blocks;
    std::vector<ceres::ResidualBlockId> residual_blocks;
    for (double* block : parameter_blocks)
    {
        if (problem.IsParameterBlockConstant(block))
        {
            continue;
        }
        // Match ceres::Covariance: parameter blocks without residual blocks are not
        // part of the problem's Jacobian (e.g. board poses with all usage disabled).
        problem.GetResidualBlocksForParameterBlock(block, &residual_blocks);
        if (residual_blocks.empty())
        {
            continue;
        }
        free_blocks.push_back(block);
    }
    if (free_blocks.empty())
    {
        return false;
    }

    ceres::Problem::EvaluateOptions eval_options;
    eval_options.parameter_blocks = free_blocks;
    ceres::CRSMatrix crs_jacobian;
    if (!problem.Evaluate(eval_options, nullptr, nullptr, nullptr, &crs_jacobian))
    {
        return false;
    }

    int ambient_dim = 0;
    tangent_dim_ = 0;
    std::vector<Eigen::Triplet<double>> projector_triplets;
    for (double* block : free_blocks)
    {
        const int ambient_size = problem.ParameterBlockSize(block);
#if CERES_VERSION_MAJOR >= 2
        const ceres::Manifold* manifold = problem.GetManifold(block);
        const int tangent_size = manifold ? manifold->TangentSize() : ambient_size;
#else
        const ceres::LocalParameterization* manifold = problem.GetParameterization(block);
        const int tangent_size = manifold ? manifold->LocalSize() : ambient_size;
#endif
        std::vector<double> plus_jacobian;
        if (manifold)
        {
            plus_jacobian.resize(static_cast<std::size_t>(ambient_size) * tangent_size);
#if CERES_VERSION_MAJOR >= 2
            if (!manifold->PlusJacobian(block, plus_jacobian.data()))
            {
                return false;
            }
#else
            if (!manifold->ComputeJacobian(block, plus_jacobian.data()))
            {
                return false;
            }
#endif
        }
        for (int row = 0; row < ambient_size; row++)
        {
            for (int col = 0; col < tangent_size; col++)
            {
                const double value = manifold ? plus_jacobian[row * tangent_size + col] : (row == col ? 1.0 : 0.0);
                if (value != 0.0)
                {
                    projector_triplets.emplace_back(ambient_dim + row, tangent_dim_ + col, value);
                }
            }
        }
        layout_[block] = BlockLayout{tangent_dim_, tangent_size};
        ambient_dim += ambient_size;
        tangent_dim_ += tangent_size;
    }
    // Depending on the ceres version, Evaluate returns the Jacobian either in the
    // tangent space directly or in the ambient space (then project per block).
    if (crs_jacobian.num_cols != tangent_dim_ && crs_jacobian.num_cols != ambient_dim)
    {
        return false;
    }

    std::vector<Eigen::Triplet<double>> jacobian_triplets;
    jacobian_triplets.reserve(crs_jacobian.values.size());
    for (int row = 0; row < crs_jacobian.num_rows; row++)
    {
        for (int idx = crs_jacobian.rows[row]; idx < crs_jacobian.rows[row + 1]; idx++)
        {
            jacobian_triplets.emplace_back(row, crs_jacobian.cols[idx], crs_jacobian.values[idx]);
        }
    }
    Eigen::SparseMatrix<double> jacobian(crs_jacobian.num_rows, crs_jacobian.num_cols);
    jacobian.setFromTriplets(jacobian_triplets.begin(), jacobian_triplets.end());

    Eigen::SparseMatrix<double> tangent_jacobian;
    if (crs_jacobian.num_cols == tangent_dim_)
    {
        tangent_jacobian = std::move(jacobian);
    }
    else
    {
        Eigen::SparseMatrix<double> projector(ambient_dim, tangent_dim_);
        projector.setFromTriplets(projector_triplets.begin(), projector_triplets.end());
        tangent_jacobian = jacobian * projector;
    }
    const Eigen::SparseMatrix<double> hessian =
        Eigen::SparseMatrix<double>(tangent_jacobian.transpose()) * tangent_jacobian;

    // Jacobi scaling to a unit diagonal: mitigates the squared condition number of
    // the normal equations and makes the rank check unit-independent.
    const Eigen::VectorXd hessian_diagonal = hessian.diagonal();
    if (hessian_diagonal.minCoeff() <= 0.0)
    {
        return false;
    }
    scale_inv_ = hessian_diagonal.cwiseSqrt().cwiseInverse();
    const Eigen::SparseMatrix<double> scaled_hessian = scale_inv_.asDiagonal() * hessian * scale_inv_.asDiagonal();

    ldlt_.compute(scaled_hessian);
    if (ldlt_.info() != Eigen::Success)
    {
        return false;
    }
    const Eigen::VectorXd diagonal = ldlt_.vectorD();
    if (diagonal.minCoeff() <= 0.0 || diagonal.minCoeff() < 1e-12 * diagonal.maxCoeff())
    {
        return false;
    }
    return true;
}

bool NormalEquationsCovariance::getBlockInTangentSpace(const double* parameter_block_1,
                                                       const double* parameter_block_2,
                                                       double* covariance_block) noexcept
{
    const auto layout_1 = layout_.find(parameter_block_1);
    const auto layout_2 = layout_.find(parameter_block_2);
    if (layout_1 == layout_.end() || layout_2 == layout_.end())
    {
        return false;
    }
    for (int col = 0; col < layout_2->second.tangent_size; col++)
    {
        Eigen::VectorXd rhs = Eigen::VectorXd::Zero(tangent_dim_);
        rhs[layout_2->second.tangent_offset + col] = scale_inv_[layout_2->second.tangent_offset + col];
        const Eigen::VectorXd solution = ldlt_.solve(rhs);
        for (int row = 0; row < layout_1->second.tangent_size; row++)
        {
            covariance_block[row * layout_2->second.tangent_size + col] =
                scale_inv_[layout_1->second.tangent_offset + row] * solution[layout_1->second.tangent_offset + row];
        }
    }
    return true;
}
