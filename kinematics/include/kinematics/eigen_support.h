/** ============================================================================
 *  @file    eigen_support.h
 *  @author  Matthew Pan (matthew.pan@queensu.ca)
 *  @date    March 25, 2024 
 *  @version 1.0 
 *  
 *  @brief Header file to implement Eigen support functions
 *  
 * ===========================================================================*/

#ifndef KINEMATICS__EIGEN_SUPPORT_H_
#define KINEMATICS__EIGEN_SUPPORT_H_

#include <Eigen/Core>

typedef Eigen::Matrix<double, Eigen::Dynamic, 5> MatrixX5d;
typedef Eigen::Matrix<double, 6, Eigen::Dynamic> Matrix6Xd;
typedef Eigen::Matrix<double, 6, 6> Matrix6d;
typedef Eigen::Matrix<double, 6, 1> Vector6d;

/**
 * @brief A templated function converts a std::vector to an Eigen matrix. 
 * Returns a zero matrix if size of vector does not equal rows*cols 
 * 
 * @param [in] vec Vector 
 * @param [in] rows Number of rows in output matrix
 * @param [in] cols Number of columns in output matrix
 * @returns Eigen matrix 

*/
template<typename Scalar>
inline static Eigen::Matrix<Scalar,-1,-1> ToEigenMatrix(const std::vector<Scalar> vec, int rows, int cols) {
    Eigen::Matrix<Scalar,-1,-1> e_mat(rows, cols);
    if (vec.size() != rows * cols)
        e_mat.setZero();

    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j)
            e_mat(i, j) = vec[(i * cols) + j];
    }
	return e_mat;
}

template<typename Scalar, std::size_t SIZE>
inline static Eigen::Matrix<Scalar,-1,-1> ToEigenMatrix(const std::array<Scalar, SIZE> arr, int rows, int cols) {
    Eigen::Matrix<Scalar,-1,-1> e_mat(rows, cols);
    if (arr.size() != rows * cols)
        e_mat.setZero();

    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j)
            e_mat(i, j) = arr[(i * cols) + j];
    }
	return e_mat;
}

template<typename Scalar, typename Matrix>
inline static std::vector< std::vector<Scalar> > fromEigenMatrix( const Matrix & M ){
	std::vector< std::vector<Scalar> > m;
	m.resize(M.rows(), std::vector<Scalar>(M.cols(), 0));
	for(size_t i = 0; i < m.size(); i++)
		for(size_t j = 0; j < m.front().size(); j++)
			m[i][j] = M(i,j);
	return m;
}

std::string EigenMatrixToString(const Eigen::MatrixXd& mat);

#endif //KINEMATICS__EIGEN_SUPPORT_H_