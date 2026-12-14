#pragma once

#include "ToolsetRegistry/ToolsetDefinition.h"
#include "HeroDynamicsTools.generated.h"

class USkeletalMesh;
class USkeletalMeshComponent;
class UMaterialInterface;
class UPhysicsAsset;
struct FMeshToMeshVertData;
struct FPointWeightMap;

namespace HeroDynamics
{
	/** How far each render vertex of one cloth section can be moved by the simulation: per vertex the largest painted max
	    distance times Scale (the component's cloth max-distance scale) over the simulation particles of its valid
	    influences (Map: NumVerts render vertices times K influences, a 0xFFFF last source index marking an unused one);
	    a particle painted under PinnedReachCm counts 0 whatever the scale (Chaos holds it kinematic before the scale
	    applies). A vertex with no valid influence reads 0. A null MaxDist (no painted map: nothing is known to be pinned)
	    reads FLT_MAX, as does a mapping that does not divide into NumVerts, so a missing source never excludes a vertex. */
	void ClothReach(TConstArrayView<FMeshToMeshVertData> Map, int32 NumVerts, const FPointWeightMap* MaxDist, float Scale,
	                TArray<float>& OutReach);

	/** The painted max distance below which Chaos holds a cloth particle kinematic (pinned to the skin): the engine's own
	    KinematicDistanceThreshold, ChaosClothingSimulationCloth.cpp:296-300, the same 0.1 as PointWeightMap.h:152
	    (IsBelowThreshold's default). */
	constexpr float PinnedReachCm = 0.1f;

	/** One physical weight map summarised: {"present", "values" (its count), "particles" (the physical mesh's), "nonzero",
	    "min", "max"}. A map whose count is not the particle count is as good as absent to Chaos (a weighted property
	    then runs at its low end, PBDWeightMap.h 163-192; a legacy max distance or backstop is off,
	    ChaosClothConstraints.cpp 994-1038). Null Map: present false. */
	TSharedRef<class FJsonObject> WeightMapStats(const FPointWeightMap* Map, int32 NumParticles);
}

/** A hero's secondary motion at runtime: what Python cannot reach. The cloth configs (UChaosClothConfig is not exposed
    to Python: its properties read back as the base class's) and the deformed vertices (skinning + Chaos cloth, computed
    on the game thread as the GPU skin cache does). Used by the PIE dynamics drive (Scripts/pie_dynamics_drive.py). */
UCLASS()
class UHeroDynamicsTools : public UToolsetDefinition
{
	GENERATED_BODY()

public:
	/** The mesh's cloth collision quality, through its clothing interactors: continuous collision on or off for every
	    Chaos clothing asset (UChaosClothingInteractor::SetCollision, each asset keeping its own collision thickness,
	    friction and self collision thickness), and the solver's substeps per frame (Substeps > 0; 0 keeps each asset's
	    own). Returns JSON {"ok", "substeps", "assets": {name: {"thickness", "friction", "self_thickness", "ccd",
	    "asset_substeps", "asset_iterations"}}, "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SetClothCollision(USkeletalMeshComponent* Mesh, bool bContinuous, int32 Substeps);

	/** Prepares a displacement heatmap: both meshes on LOD 0, Shown's cloth data readable on the game thread
	    (bWaitForParallelClothTask; Reference's cloth must be blended out, ClothBlendWeight 0), and HeatMaterial set as Shown's overlay material (drawn over its own materials), which
	    shows vertex colour red as the displacement (0 = none, 1 = the scale's top). The render path is untouched (GPU skinning). Shown and
	    Reference must use the same skeletal mesh. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString BeginDisplacementHeat(USkeletalMeshComponent* Shown, USkeletalMeshComponent* Reference,
	                                     UMaterialInterface* HeatMaterial);

	/** One frame of the heatmap: per LOD 0 render vertex, the distance between Shown's and Reference's final positions
	    (skinning + Chaos cloth, computed as the GPU skin cache does) in their own component spaces (the same animation,
	    one with the simulation and one without, side by side), over ScaleCm, written in place into the vertex colour
	    buffer BeginDisplacementHeat made. Returns JSON {"ok", "vertices", "max_cm", "cloth_vertices", "cloth_rms_cm"?
	    (the RMS offset of the vertices Shown's cloth moves), "cloth_motion_cm"? (the RMS of how far those offsets moved
	    since the previous call: the garment's motion relative to the animation, how it swings and settles; absent on a
	    take's first frame), "cloth_ripple_cm"? (the same less the cloth's mean motion this frame: how much it moves
	    other than as one sheet), "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString ApplyDisplacementHeat(USkeletalMeshComponent* Shown, USkeletalMeshComponent* Reference, float ScaleCm);

	/** This frame's cloth penetration into the body: per simulated cloth vertex (LOD 0), its depth behind the closest
	    limb triangle (enabled non-cloth sections, all three vertices on BodyBones or their leaf children, never on
	    ExcludeBones), less the depth the same vertex already had skinned before the cloth (the art's own
	    overlap there). Behind a face counts as inside only nearer the limb's axis (BodyBones[i] -> Aims[i]) than that
	    face; a vertex farther from every limb's axis than that limb's radius (its farthest vertex) is clear, unsearched.
	    A vertex the simulation cannot move (every influence's painted max distance, times the component's scale, under
	    HeroDynamics::PinnedReachCm: Chaos holds it kinematic, so it is the skin) is not tested but counted as pinned.
	    Tallied per render section of cloth. Returns JSON {"ok", "tested", "pinned", "clear", "body_triangles", "over_tol"
	    (vertices added more than TolCm), "max_cm" (the most added), "max_raw_cm" (the last three: the sum over sections
	    for the counts, the maximum for the depths), "worst": {"vertex", "section", "asset", "body_bone", "raw_cm",
	    "allowed_cm", "reach_cm", "moved_cm" (the vertex's final position from its skinned one), "cloth_weight", "point",
	    "closest"} (the worst section's), "sections": [{"section", "asset", "tested", "pinned", "clear", "over_tol",
	    "max_cm", "max_raw_cm", "worst"?, "held", "held_inside", "held_over_tol", "held_max_raw_cm", "held_worst"?}],
	    "error"?}: "held" the section's vertices the cloth does not move (pinned, or drawn from their own skin), measured
	    raw as drawn but never tested (where a garment's attach line sits against a limb). Vertices only: a triangle
	    interior crossing between them is not seen. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString MeasureClothPenetration(USkeletalMeshComponent* Mesh, const TArray<FName>& BodyBones,
	                                       const TArray<FName>& Aims, const TArray<FName>& ExcludeBones, float TolCm);

	/** The reference-pose component-space positions of the mesh's body surface around Region: LOD 0 render vertices of
	    the enabled sections that are not cloth, whose weight on Region's bones is at least Dominance. JSON {"ok", "count",
	    "xyz": [x0, y0, z0, x1, ...], "error"?}: what a garment's collider is fitted to (hero_intake_fit). */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SkinPoints(USkeletalMesh* SkeletalMesh, const TArray<FName>& Region, float Dominance);

	/** The garment at rest, as Chaos simulates it: per clothing asset its LOD 0 physical mesh's particles (reference
	    pose, component space) with each one's painted max distance (0: pinned to the skin), the asset's collision
	    thickness and its own physics asset. JSON {"ok", "assets": [{"name", "thickness_cm", "physics_asset", "xyz":
	    [x0, y0, z0, ...], "max_distance": [...]}], "error"?}: what a garment's colliders must leave clear, or they push
	    the cloth off the body where its simulation begins (hero_intake_fit, collider_autofit.skin_capsule). */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString GarmentPoints(USkeletalMesh* SkeletalMesh);

	/** Read-only: the mesh's LOD 0 sections as the clothing factory reads them (the imported model:
	    UClothingAssetFactory::ImportToLodInternal builds a physical mesh from one whole section's SoftVertices), and
	    which of their vertices are skinned to Bones. Per section: index, material slot and material, vertices,
	    triangles, disabled, its clothing asset ("" when none), original and chunked-parent section, max influences,
	    "unique_positions" (the vertices welded as the factory welds them: equal positions) and "degenerate_triangles"
	    (welded triangles of area under the factory's limit: one fails the whole import, ClothingAssetFactory.cpp
	    483-499), "picked" (vertices whose weight share on Bones is at least Dominance). A section with picked vertices
	    also carries every triangle touching one ("tris": section-local vertex indices, three per triangle) and those
	    triangles' vertices ("verts": section-local index, "xyz" reference pose component space, "share" on Bones,
	    "top_bone" the most weighted bone). Per clothing asset: LOD 0 particles and how many have that share on Bones
	    (a hint that its physical mesh reaches those vertices, not proof of spatial coverage). JSON {"ok", "sections": [...], "assets": [{"name",
	    "particles", "on_bones"}], "error"?}. Nothing is changed. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SectionSkin(USkeletalMesh* SkeletalMesh, const TArray<FName>& Bones, float Dominance);

	/** Build-time, project-owned meshes only (a path under /Game/MT/; anything else is refused): move the LOD 0
	    polygons of one section whose every vertex has at least Dominance of its weight on Bones into a section of their
	    own, through the mesh description (a new polygon group with a new material slot NewSlot, the source slot's
	    material), then commit and rebuild LOD 0 (USkeletalMesh::CommitMeshDescription). The rest of the source section
	    stays as it was, its degenerate triangles included. RebindTo (a bone; None keeps the skin): the moved vertices
	    skinned wholly to it, so what becomes cloth no longer rides the bones that drove it (the held rows and the
	    clothing asset's reference bone follow the skin). A moved vertex shared with a polygon that stays is split
	    first: the moved polygons take a copy of it (every vertex and vertex instance attribute), which is rebound, and
	    the staying geometry keeps the original with its strap-bone influences removed and the rest renormalised
	    (wholly RebindTo when nothing else is left; Scripts/strap_cloth.py body_side_weights is the same rule). Nothing
	    is saved. JSON {"ok", "source_slot", "new_slot", "moved_polygons", "moved_vertices", "border_vertices_split",
	    "border_body_kept", "border_body_rebound", "rebound_to", "new_section" (its index after the
	    rebuild), "sections", "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SplitSection(USkeletalMesh* SkeletalMesh, int32 SectionIndex, const TArray<FName>& Bones,
	                            float Dominance, const FString& NewSlot, FName RebindTo);

	/** Build-time, project-owned meshes only (/Game/MT/): a clothing asset AssetName made from LOD 0 section
	    SectionIndex the way the skeletal mesh editor's "Create Clothing Data from Section" makes it
	    (UClothingAssetFactory::CreateFromSkeletalMesh, every particle kinematic: max distance 0), added to the mesh,
	    with ConfigsFrom's cloth configs copied (that clothing asset of the same mesh; ConfigsFrom empty: the engine's
	    default configs, for a mesh with no clothing asset to copy from; self collision off, CollisionThickness set
	    when ThicknessCm > 0), and bound to the section
	    (FSkeletalMeshClothingSystemUtilities::AssignClothingToSection). Refused when the section already carries a
	    clothing asset (the binder would unbind it first). A refusal after the asset was added (a shared config that is
	    not ConfigsFrom's, a failed bind) takes it off the mesh again, so a retry can make it. Nothing is saved; paint
	    with SetClothMaxDistances. JSON {"ok",
	    "asset", "section", "particles", "configs", "configs_from" (ConfigsFrom, or "engine defaults"), "thickness_cm",
	    "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString CreateSectionCloth(USkeletalMesh* SkeletalMesh, int32 SectionIndex, const FString& AssetName,
	                                  const FString& ConfigsFrom, float ThicknessCm);

	/** CreateSectionCloth with a ribbon as the simulation mesh: the factory builds the asset from the section as
	    above (its bone names, configs and binding path unchanged), then its LOD 0 physical mesh is replaced, before
	    the configs and the binding, by the ribbon given here (Scripts/strap_ribbon.py: a tube strap's mid-surface,
	    two or three particles a row). RibbonXyz: three coordinates per particle (reference pose, component space,
	    the section's own space); RibbonTriangles: three particle indices per triangle; RibbonRows: each particle's
	    row along the strap. Each ribbon particle takes the skin weights of the nearest section particle, each weight
	    map is carried by row (the least for a max distance), and the section is then bound to the ribbon: every
	    render vertex embedded in its nearest ribbon triangle at its distance along the normal
	    (UClothingAssetCommon::BindToSkeletalMesh), so the tube is still drawn with its thickness. Refused: a
	    malformed or degenerate ribbon, more than 65535 particles, one more than 10 cm from the section anywhere, or a
	    painted weight map or mask whose size is not the section's particle count (it could not be carried; one with
	    nothing painted is reset). A particle whose triangles' normals cancel takes +X, as the engine's averaged normals
	    do. JSON as CreateSectionCloth plus "ribbon": {"particles", "triangles", "rows", "rows_without_section_particles",
	    "section_particles", "ribbon_to_section_cm", "section_to_ribbon_cm", "maps_carried", "maps_reset_unpainted",
	    "masks_carried", "masks_reset_unpainted", "binding": {"render_vertices", "mapped", "max_offset_cm", "outside_triangle", "own_skin"}}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString CreateRibbonCloth(USkeletalMesh* SkeletalMesh, int32 SectionIndex, const FString& AssetName,
	                                 const FString& ConfigsFrom, float ThicknessCm, const TArray<float>& RibbonXyz,
	                                 const TArray<int32>& RibbonTriangles, const TArray<int32>& RibbonRows);

	/** Build-time, project-owned meshes only (/Game/MT/), refused while a play session runs: each named clothing
	    asset's Chaos config set to bend by elements (bUseElements: FPBDBendingConstraints, a dihedral angle against
	    its rest angle on every edge two triangles share) or by cross-edge springs (false), with BendingStiffness,
	    FlatnessRatio (rest angles scaled by 1 - ratio: 1 = flat), BucklingRatio and BucklingStiffness, each 0..1 and
	    Low = High. The simulation builds its constraints from these when the cloth is added; no runtime setter writes
	    the element stiffness. The components drawing the mesh are re-registered; the package is marked dirty, not
	    saved. JSON {"ok", "assets": {asset: {"before": {...}, "use_bending_elements", "bending_stiffness",
	    "flatness_ratio", "buckling_ratio", "buckling_stiffness"}}, "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SetClothBendingElements(USkeletalMesh* SkeletalMesh, const TArray<FString>& AssetNames,
	                                       bool bUseElements, float Stiffness, float FlatnessRatio, float BucklingRatio,
	                                       float BucklingStiffness);

	/** Every clothing asset's cloth configs as the asset authors them: each config object's every property, exported as
	    its native text (reflection; Python sees almost none of them). JSON {"ok", "assets": {asset: {config class: {
	    property: text}}}, "error"?}: what a garment behaviour (Scripts/dynamics_behaviours.json "garments") overrides. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString ClothConfigs(USkeletalMesh* SkeletalMesh);

	/** Project-owned meshes only (/Game/MT/): each named clothing asset's own PhysicsAsset set to PhysicsAsset (None
	    clears it). Chaos builds a cloth's bone-mapped colliders from it when the simulation is created
	    (ChaosClothingSimulation.cpp 395-402), each body following its bone between substeps
	    (ChaosClothingSimulationSolver.cpp 253-286), unlike a collision source's bodies, which arrive baked in component
	    space (SkeletalMeshComponentPhysics.cpp 274-282). The components drawing the mesh are re-registered so their
	    cloth is rebuilt (what the asset's own property-change path does, ClothingAsset.cpp 1732-1752). Refused while a
	    play session runs. The change is recorded (Modify) and the mesh's package marked dirty either way. bSave: the
	    package saved too; false changes the loaded asset only (a review's A/B, restored after; the package stays dirty). JSON {"ok", "before": {asset: path or ""}, "physics_asset", "saved",
	    "bodies": ClothCollisionBodies' reply after the change, "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SetClothingPhysicsAsset(USkeletalMesh* SkeletalMesh, const TArray<FString>& AssetNames,
	                                       UPhysicsAsset* PhysicsAsset, bool bSave);

	/** Per clothing asset of the mesh, the bodies its cloth collides with besides an added collision source: its own
	    PhysicsAsset run through the engine's own extraction (FClothingSimulationCollider::ExtractPhysicsAssetCollision
	    with the asset's outer mesh's reference skeleton, as ChaosClothingSimulation.cpp 396-399 builds the collider), so
	    "mapped" counts what the solver will map: a body whose bone the mesh lacks gets bone index INDEX_NONE and stays
	    fixed in component space (ChaosClothingSimulationCollider.cpp 594-600, 455-458). JSON {"ok", "mesh", "assets":
	    [{"name", "physics_asset" (path or ""), "bodies", "mapped_bodies", "unmapped": [bone], "shapes" (spheres +
	    capsules + boxes + convexes + extruded capsules the cloth gets), "mapped_shapes", "capsules", "spheres",
	    "boxes", "convexes", "extruded"}], "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString ClothCollisionBodies(USkeletalMesh* SkeletalMesh);

	/** This frame's cloth motion away from its skinned pose, per render section of cloth (LOD 0): over the vertices the
	    simulation can move (reach at or above HeroDynamics::PinnedReachCm, as MeasureClothPenetration counts them), the
	    mean final and mean skinned component-space position; and the same for the "hem", the HemShare (0..1] of them
	    with the largest reach (the free end of the garment, where drag, lag and jiggle show). JSON {"ok", "sections":
	    [{"section", "asset", "moving", "pinned", "mean_final", "mean_skinned", "hem", "hem_min_reach_cm",
	    "hem_final", "hem_skinned", "hem_sides": [{"count", "final", "skinned"}] (the hem's halves either side of its
	    skinned mean along component X)}], "error"?}. A vertex with no painted max distance counts as free (largest
	    reach). What a drag lean, a garment pulled between the legs or a jiggle reads
	    as numbers once the pelvis and the travel are known (Scripts/cloth_motion.py). */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString ClothSectionMotion(USkeletalMeshComponent* Mesh, float HemShare);

	/** The mesh cloth as it runs on this component now: the simulation's own counts (UClothingSimulationInteractor:
	    cloths, kinematic and dynamic particles, iterations and substeps in effect, as of its last update), the
	    component's max distance scale and predicted LOD, and per clothing asset its own physics asset (path and body
	    count: what it collides with besides an added source), its LOD 0 physical mesh (particles, how many are
	    kinematic: scaled max distance under HeroDynamics::PinnedReachCm), the tethers generated for it (euclidean and
	    geodesic, counted over their batches: a tether needs a kinematic anchor) and the tether, friction and CCD values
	    the asset authors. With bParticles, each particle's animated position (component space: the physical mesh skinned
	    by its own bone weights with this frame's component-space bone transforms, the point its max distance is centred
	    on) and its scaled max distance, and where the simulation has it this frame (component space, the same order;
	    absent without a LOD 0 simulation this frame). JSON {"ok", "sim": {...}, "max_distance_scale", "predicted_lod",
	    "assets": [{"name", "physics_asset", "physics_asset_bodies", "particles", "kinematic", "tethers_euclidean",
	    "tethers_geodesic", "authored": {...}, "xyz"?, "max_distance"?, "sim_xyz"?}], "error"?}. The values our setters send to the
	    running solver (SetCollision, SetLongRangeAttachment) cannot be read back: the interactor queues them as config
	    commands and exposes no getter. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString ClothRuntimeState(USkeletalMeshComponent* Mesh, bool bParticles);

	/** Repaint the max distance of chosen particles of one clothing asset's LOD 0 physical mesh (cm, >= 0; 0 makes a
	    particle kinematic), the way the cloth paint tool's Apply does: the editor's MaxDistance painting mask when the
	    asset has one (then ApplyParameterMasks with the fixed vertex data), else the physical mesh's own weight map,
	    then the render sections' vertex contributions (which render vertices the simulation moves), the inverse masses
	    and the tethers (they anchor at the kinematic particles) rebuilt, and the packages marked dirty; nothing is
	    saved. Particles: physical mesh indices (ClothRuntimeState / GarmentPoints order). JSON {"ok", "asset",
	    "via": "mask" | "physical", "changed": [{"particle", "before", "after"}], "kinematic_before", "kinematic_after",
	    "tethers_geodesic", "tethers_euclidean", "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SetClothMaxDistances(USkeletalMesh* SkeletalMesh, const FString& AssetName,
	                                    const TArray<int32>& Particles, const TArray<float>& Values);

	/** Build-time, project-owned meshes only (/Game/MT/): one clothing asset's LOD 0 anim drive weight map, Target
	    "AnimDriveStiffness" or "AnimDriveDamping", set whole: one value per physical particle in 0..1, or Values empty to
	    empty the map (the factory's state: the drive then runs at its config's low end everywhere). The map a weighted
	    anim drive reads per particle (ChaosClothingSimulationConfig.cpp 145-154, PBDAnimDriveConstraint.cpp 25-32): the
	    config's [low, high] spans it. When the LOD has editor painting masks they are what ApplyParameterMasks pushes
	    over the physical maps (ClothLODData.cpp 70-81 clears the physical maps first), so every mask of the target is
	    set (one added, enabled, if the LOD is mask-driven and has none) with the same values, or removed when emptying,
	    and a later push keeps the map; no other cached data depends on it (inverse masses and tethers read the max
	    distances only). A map already painted (any value above 0) is replaced only with bReplace: a converted asset's own
	    map is kept unless the caller painted it. The running cloth reads the map when it is made (constraint
	    construction caches each particle's table index, PBDWeightMap.h 163-186): paint before the simulation starts.
	    Nothing is saved. JSON {"ok", "asset", "target", "particles", "before": stats, "after": stats, "mask": "set" |
	    "added" | "none" | "removed", "error"?} (stats: HeroDynamics::WeightMapStats). */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SetClothWeightMap(USkeletalMesh* SkeletalMesh, const FString& AssetName, const FString& Target,
	                                 const TArray<float>& Values, bool bReplace);

	/** A render-only offset of chosen vertices on this component, nothing in any asset changed: an external morph set
	    (USkinnedMeshComponent::AddExternalMorphSet, the mechanism the ML Deformer drives) on LOD 0, at weight 1. Every
	    LOD 0 render vertex of an enabled non-cloth section within MatchCm of Positions[i] (reference pose, component
	    space: SkinPoints' positions, so a seam's split vertices all move) is moved by Offsets[i] in the reference pose,
	    before skinning, so it rides its bones. Skinning, the cloth's own skinned (kinematic) particles, its collision
	    and every CPU read of the mesh are untouched: only what is drawn moves. SetId names the set on the component
	    (adding one with the same id replaces it); empty Positions removes it. The weight is reset to 0 when the
	    component registers again or changes its mesh (SkinnedMeshComponent.cpp RefreshExternalMorphTargetWeights): call
	    it after the component is set up, on the game thread. It is drawn through the GPU skinning's morph pass:
	    with the GPU skin cache off, only by materials compiled for morph targets ("materials_not_for_morphs" names
	    those that are not). JSON {"ok", "set", "positions", "matched" (positions that found a vertex), "vertices",
	    "sections", "unmatched": [index, ...], "materials_not_for_morphs", "skin_cache_mode", "weight", "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SetVertexOffsets(USkeletalMeshComponent* Mesh, int32 SetId, const TArray<FVector>& Positions,
	                                const TArray<FVector>& Offsets, float MatchCm);

	/** The weights of external morph sets SetVertexOffsets added on this component's LOD 0 (SetIds[i] at Weights[i],
	    clamped to [0, 1]); the drawn offset of a vertex is the weighted sum of its sets' offsets. Game thread, every tick
	    it changes: the weights reach the render with the component's dynamic data (MarkRenderDynamicDataDirty; a render
	    after this tick sends it, SceneRendering.cpp BeginRenderingViewFamily -> SendAllEndOfFrameUpdates). Refuses a set
	    id the component does not carry, an id given twice or a weight that is not finite (nothing set). JSON {"ok",
	    "sets", "weights": [...], "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SetVertexOffsetWeights(USkeletalMeshComponent* Mesh, const TArray<int32>& SetIds,
	                                      const TArray<float>& Weights);

	/** Offset chosen particles' animation targets of one clothing asset on this component, every solver step, nothing
	    in any asset changed: each particle is driven as if its LOD 0 physical-mesh rest position were moved by
	    Offsets[i] and its rest normal turned by Rotations[i] (axis x radians), both reference pose, component space.
	    A pre-solve callback on the component's Chaos cloth solver (FPhysicsSolverEvents::AddPreAdvanceCallback,
	    broadcast after the cloth's skinning and pre-simulation transforms, before the step:
	    ChaosClothingSimulationSolver.cpp UpdateCloths / EventPreSolve) adds the offset skinned by the particle's own
	    bone weights with this step's bone matrices (sum_k w_k RefToLocal_k d, then the component-to-solver transform
	    SkinPhysicsMesh uses), recomputes the particle's animation velocity from its offset target, carries the offset
	    into the previous target on the first step and after a LOD switch, and into the particle itself after a reset
	    (a reset: every offset particle at rest on its raw target; the solver then starts it there). Held (kinematic)
	    particles go where their targets go; free ones have their max distance, backstop and anim drive centred there.
	    Only the targets move: the solver's springs, bending and tethers keep the authored rest data, so the offsets
	    should keep the piece's own lengths (cloth_belt's isometric bend). Applied on the cloth's LOD 0 only (other
	    LODs have other particles: counted as skipped). Refused when the component's ClothBlendWeight is under 1, when
	    render LOD 0 draws the asset from another cloth LOD, or when a LOD 0 render vertex the offset particles carry
	    takes any share of its own skin (the skin cache's cloth weight under 1: it would not follow, the drawn cloth
	    would tear); nothing is changed then. Registered and removed only with the component's cloth task idle
	    (WaitForExistingParallelClothSimulation_GameThread); a new call replaces the component's set (the previous
	    targets' offsets carried over), empty Particles removes it (the previous targets keep it one step); a destroyed
	    component's or simulation's callback goes with its solver. One asset per component. JSON {"ok", "asset",
	    "particles", "max_offset_cm", "render_vertices", "render_carried", "render_static_share", "render_pinned",
	    "render_least_cloth_weight", "removed"?, "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SetClothParticleOffsets(USkeletalMeshComponent* Mesh, const FString& AssetName,
	                                       const TArray<int32>& Particles, const TArray<FVector>& Offsets,
	                                       const TArray<FVector>& Rotations);

	/** What SetClothParticleOffsets' callback has done on this component so far: JSON {"ok", "registered", "asset",
	    "solver_same" (the component still runs the solver it was registered on), "steps", "applied", "skipped_lod",
	    "skipped_mismatch", "fresh", "resets", "max_applied_cm", "cloth_blend_weight", "error"?}. Waits for the cloth
	    task first. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString ClothParticleOffsetsStatus(USkeletalMeshComponent* Mesh);

	/** Every component's SetClothParticleOffsets callback removed (the module's shutdown: no solver may keep a
	    callback into unloaded code). */
	static void RemoveAllClothParticleOffsets();

	/** Keep one clothing asset's animation targets out of its collision bodies, every solver step, nothing in any asset
	    changed (a pre-solve callback, as SetClothParticleOffsets; registered after it, so it runs after it). The bodies:
	    ReferenceBodies' spheres, capsules and tapered capsules (the cloth collision physics asset), posed each step by
	    the cloth mesh's bone transforms, depth as FTaperedCapsule::PhiWithNormal measures it. Per particle of the
	    asset's LOD 0: a held one (kinematic in the solver this step) may be as deep in each body as its rest position
	    is at the reference pose (an overlap of the art stays), floored at minus the asset's collision thickness; a free
	    one is kept a thickness out (collision demands it). The excesses, each along its body's outward normal, are
	    summed (two passes) and added to the target, continuous in the depth (no pop when a body enters or leaves), and
	    the animation velocity recomputed. Held particles go there (the solver sets them to their interpolated
	    targets); free ones have their max distance, backstop and anim drive centred there (ChaosClothConstraints.cpp
	    1010, 1043-1044, 1087). Applied on the cloth's LOD 0 only. bEnable false removes the asset's callback. Several
	    assets per component, one callback each. JSON {"ok", "asset", "particles", "thickness_cm", "bodies",
	    "allowance_inside" (particles inside a body at the reference pose), "allowance_max_cm", "removed"?, "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SetClothSurfaceRide(USkeletalMeshComponent* Mesh, const FString& AssetName,
	                                   UPhysicsAsset* ReferenceBodies, bool bEnable);

	/** Limit how fast a ride moves its asset's held (kinematic) targets, off by default: per held particle its offset
	    from the raw target follows the exact push at most SpeedCmS (cm/s) and changes velocity at most AccelCmS2
	    (cm/s^2, vector norms, the solver step's time), aimed with bAnticipate at the push predicted one step ahead (each
	    body's bone advanced rigidly by its last step's motion), then pushed out again to at most FloorCm past its
	    allowance (the floor: a top that lags is never deeper than that). Free particles stay exact. The state is kept in
	    component space and restarts at the exact push on a solver reset, a LOD or mismatch skip and on setting; an update
	    of zero time advances nothing. bEnable false turns it off. Needs SetClothSurfaceRide on the asset first, its
	    callback still running (refused when the component's cloth simulation was rebuilt since: set the ride again). JSON
	    {"ok", "asset", "limit", "speed_cm_s", "accel_cm_s2", "floor_cm", "anticipate", "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SetClothSurfaceRideLimit(USkeletalMeshComponent* Mesh, const FString& AssetName, float SpeedCmS,
	                                        float AccelCmS2, float FloorCm, bool bAnticipate, bool bEnable);

	/** Whether a ride pushes its asset's free (simulated) particles' targets too (bPushFree true, the default as set by
	    SetClothSurfaceRide) or rides the held rows only (false: a free target stays where the skin puts it, and its
	    max distance and anim drive are centred there). Needs SetClothSurfaceRide on the asset first, its callback still
	    running (refused when the component's cloth simulation was rebuilt since). JSON {"ok",
	    "asset", "push_free", "error"?}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString SetClothSurfaceRideFree(USkeletalMeshComponent* Mesh, const FString& AssetName, bool bPushFree);

	/** What each SetClothSurfaceRide callback on this component has done so far: JSON {"ok", "assets": {name: {"steps",
	    "applied", "skipped_lod", "skipped_mismatch", "zero_steps", "resets", "solver_same", "bodies", "thickness_cm",
	    "pushed_last", "pushed_held_last", "max_push_cm", "max_held_push_cm", "max_free_push_cm", "mean_us", "max_us",
	    "limit": {"on", "speed_cm_s", "accel_cm_s2", "floor_cm", "anticipate", "limited_steps", "restarts",
	    "peak_lag_cm", "peak_floor_push_cm", "peak_held_in_cm" (deepest held target past its allowance as applied),
	    "peak_held_accel_cm_s2", "peak_held_step_cm"}, "push_free", "peak_turn_deg", "peak_push_change_cm", "flips"
	    (a particle's total offset over 1 cm that turned past 90 deg since the last step: the sum over bodies, readback
	    only)}}}: the peaks
	    since the last bResetPeaks read (the callback's endpoints, not the substeps between them). "ok" is false, with
	    "error" naming them, when any ride's callback no longer runs (its "solver_same" false: the simulation was rebuilt
	    since it was set); the counters are still reported. Waits for the cloth task first. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Dynamics", meta = (AICallable))
	static FString ClothSurfaceRideStatus(USkeletalMeshComponent* Mesh, bool bResetPeaks);

	/** Every SetClothSurfaceRide callback removed (module shutdown). */
	static void RemoveAllClothSurfaceRides();
};
