Compares the particle filter resampling algorithms in mrpt::bayes::CParticleFilterCapable (multinomial, residual, stratified, systematic).

For many random sets of particle weights, it measures the difference between
the weights and the fraction of resampled copies of each particle, and saves
the results of each algorithm to text files. The algorithms are explained in
[particle filters in MRPT](https://docs.mrpt.org/reference/latest/tutorial-particle-filters.html).
