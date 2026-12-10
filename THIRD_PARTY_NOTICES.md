# Third-party notices and source attribution

This notice does not assign a blanket license to the authors' code, benchmark, or manuscript. Existing component terms continue to apply.

| Component | Released location | Applicable notices |
|---|---|---|
| nlohmann/json | `native/third_party/json.hpp` | MIT; `native/third_party/json.LICENSE` |
| OMPL Reeds–Shepp/Dubins sources and adaptation | `native/src/rs.cpp`, original reference files under `native/third_party` | Rice University/OMPL BSD notices retained in source |
| HC/CC steering | `native/third_party/steering_functions` | Apache-2.0 LICENSE, NOTICE, and 3rd-party-licenses.txt retained; includes separately attributed OMPL and CC Steer material |
| CommonParking search/CG adaptations | `native/src/external_cg.cpp`, `external_rrt.cpp`, `external_sampling.cpp` | Source repository GPL-3.0 retained in `licenses/CommonParking-GPL-3.0.txt`; source attribution retained in each adapter |
| LIOM strategy/source reference | `native/src/external_optimization.cpp` | ParkingMotionPlanningTITS21 GPL-3.0 retained in `licenses/ParkingMotionPlanningTITS21-GPL-3.0.txt`; formulation/source references retained in implementation evidence |
| HA_CG upstream materials | `licenses/HA_CG` | Upstream Apache-2.0 LICENSE, NOTICE, and third-party notices preserved |
| C-MINLP reference | C-MINLP portion of `native/src/external_optimization.cpp` | Author repository and paper attribution retained; the referenced checkout has no root license, so no additional license is inferred |
| Ipopt and HSL/MA27 | External runtime dependency, not distributed | Obtain and use under the respective providers' terms; see `docs/DEPENDENCIES.md` |

The steering-functions upstream commit is recorded in its `UPSTREAM_COMMIT.txt`. The CommonParking source attribution includes its referenced commit. Bundled third-party files retain their original copyright and license headers. The GPL texts accompany the corresponding source adaptations and references; they are not a declaration that all unrelated repository material is relicensed.

The runtime DLLs used for the recorded optimization experiments are not included. No redistribution permission is inferred for the local HSL/MA27 libraries. Their fingerprints are retained solely to identify the measured environment.
