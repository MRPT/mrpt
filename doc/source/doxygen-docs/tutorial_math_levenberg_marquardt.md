\page tutorial_math_levenberg_marquardt Levenberg-Marquardt algorithm with numeric Jacobians

[TOC]

# 1. Examples

If you prefer directly jumping to example code, see:

- \ref math_optimize_lm_example

# 2. Introduction

This page describes the Levenberg-Marquardt (LM) optimization algorithm, and
how to use its implementation in the `mrpt-math` C++ library,
mrpt::math::CLevenbergMarquardtTempl, which estimates the derivatives
numerically, so the user only needs to provide the error function.

The notation and the algorithm follow Algorithm 3.16 of the report
\cite madsen2004methods

# 3. Algorithm description

The LM method is an iterative minimization of a sum of squared errors, based on
a modification of the Gauss-Newton method. Here, the derivatives of the cost
function are not assumed to be available in closed form, so they are
approximated by [finite differences](https://en.wikipedia.org/wiki/Finite_difference).

Let \f$ \mathbf{x} \in \mathbb{R}^n \f$ be the parameter vector to be optimized.
We want to find the optimal \f$\mathbf{x}^\star\f$ that minimizes the scalar
error function \f$F(\cdot)\f$:

\f[
\mathbf{x}^\star = \arg \min_{\mathbf{x}} F(\mathbf{x})
\f]

with:

\f[
F(\mathbf{x}) = \frac{1}{2} \| \mathbf{f}(\mathbf{x}) \|^2 = \frac{1}{2} \mathbf{f}^\top(\mathbf{x}) \mathbf{f}(\mathbf{x})
\f]

The function \f$ \mathbf{f}: \mathbb{R}^n \to \mathbb{R}^m \f$ returns the
vector of residuals (errors), typically the difference between some model
predictions and the observed data. A very simple, linear example would be
\f$ \mathbf{f}(\mathbf{x}) = \mathbf{b} - \mathbf{A}\mathbf{x} \f$, but in the
following \f$ \mathbf{f}(\cdot)\f$ can have any form:

\f[
\mathbf{f}(\mathbf{x}) = \left( f_1(\mathbf{x}) ~~ \ldots ~~ f_m(\mathbf{x}) \right) ^\top
\f]

The Jacobian of the residuals is the \f$ m \times n \f$ matrix:

\f[
 \mathbf{J}_{ij}(\mathbf{x}) = \frac{\partial f_i}{\partial x_j}, ~~~~ i=1,\ldots,m ~~~~ j=1,\ldots,n
\f]

which, lacking closed-form expressions, is estimated with central finite
differences, using a user-given increment \f$ \Delta_j \f$ for each variable
(with \f$ \mathbf{e}_j \f$ the \f$ j \f$-th unit vector):

\f[
 \mathbf{J}_{ij}(\mathbf{x}) \simeq \frac{ f_i(\mathbf{x}+\Delta_j \mathbf{e}_j) - f_i(\mathbf{x}-\Delta_j \mathbf{e}_j) }{2\Delta_j}
\f]

The gradient of \f$ F \f$ is \f$ \mathbf{g}(\mathbf{x}) = \mathbf{J}(\mathbf{x})^\top \mathbf{f}(\mathbf{x}) \f$,
and its \f$ n \times n \f$ Hessian is approximated (Gauss-Newton) by:

\f[
 \mathbf{H}(\mathbf{x}) \simeq \mathbf{J}(\mathbf{x})^\top \mathbf{J}(\mathbf{x})
\f]

so, around the current estimate, the cost is approximated by the quadratic
model:

\f[
 F(\mathbf{x}+\mathbf{h}) \simeq L(\mathbf{h}) = F(\mathbf{x}) + \mathbf{h}^\top \mathbf{g}(\mathbf{x}) + \frac{1}{2} \mathbf{h}^\top \mathbf{H}(\mathbf{x}) \mathbf{h}
\f]

Starting from an initial guess \f$ \mathbf{x}_0 \f$, given by the user, each
iteration computes the step:

\f[
 \mathbf{h}_{lm} = - ( \mathbf{H}(\mathbf{x}) + \lambda \mathbf{I} )^{-1} \mathbf{g}(\mathbf{x})
\f]

The damping factor \f$ \lambda > 0 \f$ blends between Gauss-Newton steps (small
\f$ \lambda \f$, fast convergence near the minimum) and short steps along the
negative gradient (large \f$ \lambda \f$, robust far from it). It is adapted
with the gain ratio between the actual and the predicted decrease of the cost:

\f[
 \varrho = \frac{F(\mathbf{x}) - F(\mathbf{x}+\mathbf{h}_{lm})}{L(\mathbf{0}) - L(\mathbf{h}_{lm})}
\f]

The whole algorithm is:

1. \f$ \mathbf{x} = \mathbf{x}_0 \f$, \f$ \lambda = \tau \max_i H_{ii} \f$, \f$ \nu = 2 \f$.
2. Repeat, until \f$ \| \mathbf{g} \|_\infty \le \epsilon_1 \f$, or
   \f$ \| \mathbf{h}_{lm} \| < \epsilon_2 (\| \mathbf{x} \| + \epsilon_2) \f$,
   or the maximum number of iterations is reached:
   - Compute \f$ \mathbf{h}_{lm} \f$ and \f$ \varrho \f$.
   - If \f$ \varrho > 0 \f$ (the cost decreased): accept the step,
     \f$ \mathbf{x} \leftarrow \mathbf{x} + \mathbf{h}_{lm} \f$, update
     \f$ \mathbf{J}, \mathbf{H}, \mathbf{g} \f$, and reduce the damping:
     \f$ \lambda \leftarrow \lambda \max \left( \frac{1}{3}, 1 - (2\varrho - 1)^3 \right) \f$,
     \f$ \nu = 2 \f$.
   - Otherwise, reject the step and increase the damping:
     \f$ \lambda \leftarrow \nu \lambda \f$, \f$ \nu \leftarrow 2 \nu \f$.

# 4. C++ implementation

The LM algorithm is implemented in the C++ template class
mrpt::math::CLevenbergMarquardtTempl, and mrpt::math::CLevenbergMarquardt is
its instantiation for vectors of `double` (mrpt::math::CVectorDouble).

The user provides a function with the residuals \f$ \mathbf{f}(\mathbf{x}) \f$.
Its second argument is an arbitrary user parameter (by default, of the same
vector type), passed unmodified by `execute()`, e.g. with the data to fit. This
example fits the model \f$ y = a \exp(b t) \f$ to a set of points
\f$ (t_i, y_i) \f$, with \f$ \mathbf{x} = (a, b) \f$:

```cpp
#include <mrpt/math/CLevenbergMarquardt.h>

#include <cmath>
#include <iostream>

using mrpt::math::CVectorDouble;

// Data to fit, interleaved: t_0, y_0, t_1, y_1, ...
// (generated with y = 2 exp(-0.5 t))
CVectorDouble data;
for (int i = 0; i < 20; i++)
{
  const double t = 0.25 * i;
  data.push_back(t);
  data.push_back(2.0 * std::exp(-0.5 * t));
}

// Residuals of the model y = a exp(b t), with x = (a, b):
const auto residuals = [](const CVectorDouble& x, const CVectorDouble& d, CVectorDouble& err)
{
  const size_t n = d.size() / 2;
  err.resize(n);
  for (size_t i = 0; i < n; i++)
  {
    err[i] = x[0] * std::exp(x[1] * d[2 * i]) - d[2 * i + 1];
  }
};

CVectorDouble x0(2);
x0[0] = 1.0;  // initial guess of a
x0[1] = 0.0;  // initial guess of b

CVectorDouble increments(2);  // Delta_j, for the numeric Jacobian
increments.fill(1e-6);

mrpt::math::CLevenbergMarquardt lm;
mrpt::math::CLevenbergMarquardt::TResultInfo info;
CVectorDouble x;
lm.execute(x, x0, residuals, increments, data, info);

std::cout << "Optimal x: " << x << "\nIterations: " << info.iterations_executed
          << "\nFinal squared error: " << info.final_sqr_err << "\n";
```

Optional arguments of `execute()`, after the output info:

- `verbosity`: logging level (default: `LVL_INFO`).
- `maxIter` (default: 200), `tau` (\f$ \tau \f$, default: 1e-3), `e1` and
  `e2` (\f$ \epsilon_1, \epsilon_2 \f$, default: 1e-8): see the algorithm above.
- `returnPath` (default: true): whether to store the estimate after each
  iteration in `TResultInfo::path`.
- `x_increment_adder`: replaces the update \f$ \mathbf{x} + \mathbf{h} \f$ by
  any other operation, e.g. for optimization on manifolds (like SE(3) poses).
  In that case, the Jacobian is estimated with respect to the increment.

Besides the optimal \f$ \mathbf{x} \f$, mrpt::math::CLevenbergMarquardtTempl::TResultInfo
returns the initial and final squared errors (\f$ \| \mathbf{f} \|^2 \f$), the
number of iterations, the last residual vector, the path of the estimate,
and the Gauss-Newton Hessian \f$ \mathbf{H} = \mathbf{J}^\top \mathbf{J} \f$ at
the solution: if the residuals have a covariance \f$ \sigma^2 \mathbf{I} \f$,
the covariance of the optimal parameters can be approximated by
\f$ \sigma^2 \mathbf{H}^{-1} \f$.

The image below shows the path from the initial guess to the minimum in the
example \ref math_optimize_lm_example, whose only residual is
\f$ f(x,y) = 1-\cos(x+1)\cos(xy+1) \f$, shown as a surface:

![Levenberg-Marquardt C++ example output](Optimize-lm-example-func.png)
