# External Benchmark Dataset Attribution and License

## Dataset Information

| Attribute | Details |
|---|---|
| Dataset | Moving AI Random512 |
| Provider | Moving AI Lab |
| Original Contributor | Nathan R. Sturtevant / HOG2 |
| Category | Artificial Random Grid Benchmarks |
| Map Dimensions | 512 × 512 |
| License | Open Data Commons Attribution License (ODC-By) |
| License Verification Date | December 12, 2026 |

## Original Dataset Sources

- Moving AI Lab:
  https://www.movingai.com/

- Grid-Based Pathfinding Benchmarks:
  https://www.movingai.com/benchmarks/grids.html

- Random Grid Benchmark Collection:
  https://movingai.com/benchmarks/random/index.html

- Benchmark File Format Documentation:
  https://movingai.com/benchmarks/formats.html

## Dataset License

The Moving AI benchmark website identifies its
benchmark data as available under the Open Data
Commons Attribution License (ODC-By).

License text:

https://opendatacommons.org/licenses/by/1-0/

The external benchmark data remains subject to
its original licensing terms and any applicable
rights in individual dataset contents.

The software license associated with this project
does not supersede or replace the original
dataset license.

## Attribution Notice

This project and its external benchmark results
contain information from the Moving AI Grid-Based
Pathfinding Benchmarks, made available under the
Open Data Commons Attribution License.

Dataset:
https://www.movingai.com/benchmarks/grids.html

License:
https://opendatacommons.org/licenses/by/1-0/

Original dataset attribution is retained.

## Dataset Subset Used in This Research

The experimental evaluation uses the following
nine Random512 maps.

| Obstacle Density | Map Identifiers |
|---|---|
| 10% | random512-10-0, random512-10-1, random512-10-2 |
| 20% | random512-20-0, random512-20-1, random512-20-2 |
| 30% | random512-30-0, random512-30-1, random512-30-2 |

The corresponding scenario files are used to
select navigation problems from the following
scenario buckets:

- 10
- 25
- 50
- 75
- 100

A total of 45 external benchmark navigation
problems are evaluated.

## Dataset Adaptation

The project interprets the original benchmark
maps using a four-connected, uniform unit-cost
movement model.

The original benchmark reference path costs
are based on octile movement assumptions.

An independent Breadth-First Search reference
is therefore computed for each navigation
problem under the project's movement model.

The experimental results represent the
project-specific evaluation methodology and
should not be interpreted as original Moving AI
benchmark results.

## Required Academic Citation

Sturtevant, N. R. (2012).
Benchmarks for Grid-Based Pathfinding.

IEEE Transactions on Computational Intelligence
and AI in Games, 4(2), 144–148.

https://doi.org/10.1109/TCIAIG.2012.2197681

### BibTeX

```bibtex
@article{sturtevant2012benchmarks,
    title = {Benchmarks for Grid-Based Pathfinding},
    author = {Sturtevant, Nathan R.},
    journal = {IEEE Transactions on Computational
               Intelligence and AI in Games},
    volume = {4},
    number = {2},
    pages = {144--148},
    year = {2012},
    doi = {10.1109/TCIAIG.2012.2197681}
}
```

## Ownership and Acknowledgment

The Moving AI benchmark datasets are externally
sourced research resources.

The author of this project does not claim
original ownership or authorship of these
benchmark datasets.

The original project contributions consist of
algorithm implementations, simulation architecture,
dataset integration, experimental methodology,
comparative analysis, and research visualizations.

All applicable original dataset notices and
attribution requirements must be preserved.
