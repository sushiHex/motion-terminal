// Build-time cloth for vertices that are not cloth yet (a hero's thin straps), on a project-owned duplicate of the
// hero's mesh only. The engine builds a clothing asset from one WHOLE section (ClothingAssetFactory.cpp 131-209,
// 324-534: every vertex a particle, one degenerate welded triangle refuses the import) and binding maps every render
// vertex of the section onto its nearest simulation triangle with no distance cutoff (ClothingMeshUtils.cpp 440-486),
// so the straps are first moved into a section of their own (SplitSection), then made cloth (CreateSectionCloth).
// A strap modelled as a tube is a closed surface that keeps its curve when its own vertices simulate it, so it is made
// cloth on a flat ribbon along its mid-surface instead (CreateRibbonCloth: the ribbon Scripts/strap_ribbon.py reads
// off the section replaces the asset's physical mesh before the section is bound to it, and the tube is drawn on it).
// Scripts/strap_cloth.py drives both through asset_pipeline.realize and paints the result.

#include "HeroDynamicsTools.h"

#include "Algo/Count.h"                               // the ribbon's unused particles
#include "ChaosCloth/ChaosClothConfig.h"
#include "ClothLODData.h"                             // FClothLODDataCommon: the ribbon replaces its physical mesh
#include "ClothPhysicalMeshData.h"
#include "ClothTetherData.h"
#include "ClothVertBoneData.h"
#include "PointWeightMap.h"                           // EWeightMapTargetCommon, FPointWeightMap
#include "ClothConfig.h"                              // UClothSharedConfigCommon
#include "ClothingAsset.h"
#include "ClothingAssetFactoryInterface.h"
#include "ClothingSystemEditorInterfaceModule.h"
#include "Engine/SkeletalMesh.h"
#include "HeroToolJson.h"
#include "MeshDescription.h"
#include "Modules/ModuleManager.h"
#include "Rendering/SkeletalMeshLODModel.h"
#include "Rendering/SkeletalMeshModel.h"
#include "SkeletalMeshAttributes.h"
#include "SkeletalMeshClothingSystemUtilities.h"
#include "SkeletalMeshTypes.h"                        // FScopedSkeletalMeshPostEditChange
#include "SkinnedAssetCompiler.h"
#include "BoneWeights.h"                              // UE::AnimationCore::FBoneWeight: the rebind
#include "ChaosCloth/ChaosClothingSimulationCollider.h"   // ExtractPhysicsAssetCollision: the collider as the engine builds it
#include "ClothCollisionData.h"
#include "ComponentReregisterContext.h"
#include "Components/SkeletalMeshComponent.h"
#include "Editor.h"                                   // GEditor->PlayWorld
#include "FileHelpers.h"                              // UEditorLoadingAndSavingUtils::SavePackages
#include "PhysicsEngine/PhysicsAsset.h"
#include "PhysicsEngine/SkeletalBodySetup.h"
#include "UObject/Package.h"
#include "UObject/UObjectIterator.h"

using HeroToolJson::Fail;
using HeroToolJson::ToJson;

namespace
{
	/** Only a project-owned asset may be edited here: the licensed meshes stay as shipped. */
	bool ProjectOwned(const USkeletalMesh* Mesh, FString& Why)
	{
		const FString Path = Mesh ? Mesh->GetPathName() : FString();
		if (!Path.StartsWith(TEXT("/Game/MT/")))
		{
			Why = FString::Printf(TEXT("refused: %s is not a project-owned mesh under /Game/MT/"), *Path);
			return false;
		}
		return true;
	}

	/** Waits for the mesh's asynchronous build (a PostEditChange may start one) so its imported model can be read. */
	void FinishBuild(USkeletalMesh* Mesh)
	{
		USkinnedAsset* Assets[] = {Mesh};
		FSkinnedAssetCompilingManager::Get().FinishCompilation(Assets);
	}

	int32 SectionOfSlot(USkeletalMesh* Mesh, FName Slot)
	{
		const FSkeletalMeshModel* Model = Mesh->GetImportedModel();
		if (!Model || Model->LODModels.Num() == 0)
		{
			return INDEX_NONE;
		}
		const TArray<FSkeletalMaterial>& Materials = Mesh->GetMaterials();
		const FSkeletalMeshLODModel& Lod = Model->LODModels[0];
		for (int32 s = 0; s < Lod.Sections.Num(); ++s)
		{
			const int32 M = Lod.Sections[s].MaterialIndex;
			if (Materials.IsValidIndex(M) && Materials[M].MaterialSlotName == Slot)
			{
				return s;
			}
		}
		return INDEX_NONE;
	}

	// One element's value of one mesh description attribute copied onto another element, for every channel: the three
	// reference kinds TAttributesSet::ForEach hands out (MeshAttributeArray.h 2390-2405: a single value, a fixed-size
	// array, an unbounded array). The source is copied out first: a set on an unbounded array may reallocate the
	// storage a view of the source points into.
	template <typename IdType, typename T>
	void CopyElement(TMeshAttributesRef<IdType, T> Ref, IdType To, IdType From)
	{
		for (int32 Ch = 0; Ch < Ref.GetNumChannels(); ++Ch)
		{
			const T Value = Ref.Get(From, Ch);
			Ref.Set(To, Ch, Value);
		}
	}

	template <typename IdType, typename T>
	void CopyElement(TMeshAttributesRef<IdType, TArrayView<T>> Ref, IdType To, IdType From)
	{
		for (int32 Ch = 0; Ch < Ref.GetNumChannels(); ++Ch)
		{
			const TArrayView<T> Src = Ref.Get(From, Ch);
			const TArray<T> Value(Src.GetData(), Src.Num());
			Ref.Set(To, Ch, TArrayView<const T>(Value));
		}
	}

	template <typename IdType, typename T>
	void CopyElement(TMeshAttributesRef<IdType, TArrayAttribute<T>> Ref, IdType To, IdType From)
	{
		for (int32 Ch = 0; Ch < Ref.GetNumChannels(); ++Ch)
		{
			const TArrayView<T> Src = Ref.Get(From, Ch).ToArrayView();
			const TArray<T> Value(Src.GetData(), Src.Num());
			Ref.SetArrayView(To.GetValue(), Ch, TArrayView<const T>(Value));
		}
	}

	/** A copy of vertex `From`: a new vertex with every vertex attribute of it (position, skin weights of every
	    profile, morph target deltas, whatever the description carries). */
	FVertexID CopyVertex(FMeshDescription& Description, const FVertexID From)
	{
		const FVertexID To = Description.CreateVertex();
		Description.VertexAttributes().ForEach([&](const FName, auto Ref) { CopyElement(Ref, To, From); });
		return To;
	}

	/** A copy of vertex instance `From` on vertex `Vertex`: every vertex instance attribute (normal, tangent, binormal
	    sign, UVs, colour, morph normal deltas, ...). */
	FVertexInstanceID CopyVertexInstance(FMeshDescription& Description, const FVertexInstanceID From, const FVertexID Vertex)
	{
		const FVertexInstanceID To = Description.CreateVertexInstance(Vertex);
		// not the topology index: the instance's own vertex (MeshDescription.cpp 108) was just set to the copy, and
		// copying it would point the new instance back at the original vertex
		const FName Parent = MeshAttribute::VertexInstance::VertexIndex;
		Description.VertexInstanceAttributes().ForEach([&](const FName Name, auto Ref)
		{
			if (Name != Parent)
			{
				CopyElement(Ref, To, From);
			}
		});
		return To;
	}
}

FString UHeroDynamicsTools::SplitSection(USkeletalMesh* SkeletalMesh, int32 SectionIndex, const TArray<FName>& Bones,
                                         float Dominance, const FString& NewSlot, FName RebindTo)
{
	FString Why;
	if (!ProjectOwned(SkeletalMesh, Why))
	{
		return Fail(Why);
	}
	FinishBuild(SkeletalMesh);
	const FSkeletalMeshModel* Model = SkeletalMesh->GetImportedModel();
	if (!Model || !Model->LODModels.Num() || !Model->LODModels[0].Sections.IsValidIndex(SectionIndex))
	{
		return Fail(FString::Printf(TEXT("no LOD 0 section %d"), SectionIndex));
	}
	const FName Slot(*NewSlot);
	TArray<FSkeletalMaterial> Materials = SkeletalMesh->GetMaterials();
	for (const FSkeletalMaterial& M : Materials)
	{
		if (M.MaterialSlotName == Slot || M.ImportedMaterialSlotName == Slot)
		{
			return Fail(FString::Printf(TEXT("the mesh already has a material slot %s"), *NewSlot));
		}
	}
	const int32 SourceMaterial = Model->LODModels[0].Sections[SectionIndex].MaterialIndex;
	if (!Materials.IsValidIndex(SourceMaterial))
	{
		return Fail(TEXT("the section's material slot is not on the mesh"));
	}
	// the section's polygon group in the mesh description: the one carrying its imported material slot name (the
	// builder maps polygon groups to material slots by that name, SkeletalMeshLODImporterData.cpp 2786-2795)
	const FName SourceSlot = Materials[SourceMaterial].ImportedMaterialSlotName;
	FMeshDescription* Description = SkeletalMesh->HasMeshDescription(0) ? SkeletalMesh->GetMeshDescription(0) : nullptr;
	if (!Description)
	{
		return Fail(TEXT("LOD 0 has no mesh description to edit"));
	}
	FSkeletalMeshAttributes Attributes(*Description);
	TPolygonGroupAttributesRef<FName> SlotNames = Attributes.GetPolygonGroupMaterialSlotNames();
	TArray<FPolygonGroupID> Groups;
	for (const FPolygonGroupID G : Description->PolygonGroups().GetElementIDs())
	{
		if (SlotNames[G] == SourceSlot)
		{
			Groups.Add(G);
		}
	}
	if (Groups.Num() != 1)
	{
		return Fail(FString::Printf(TEXT("%d polygon groups carry the slot %s (one expected)"), Groups.Num(),
		                            *SourceSlot.ToString()));
	}
	const FReferenceSkeleton& Skeleton = SkeletalMesh->GetRefSkeleton();
	const TSet<FName> Wanted(Bones);
	FSkinWeightsVertexAttributesRef Weights = Attributes.GetVertexSkinWeights();
	TMap<FVertexID, bool> Picked;
	const auto IsPicked = [&](const FVertexID V)
	{
		if (const bool* Hit = Picked.Find(V))
		{
			return *Hit;
		}
		const FVertexBoneWeights W = Weights.Get(V);
		float Sum = 0.f, Mine = 0.f;
		for (int32 k = 0; k < W.Num(); ++k)
		{
			const float X = W[k].GetWeight();
			const int32 B = W[k].GetBoneIndex();
			Sum += X;
			Mine += Skeleton.IsValidIndex(B) && Wanted.Contains(Skeleton.GetBoneName(B)) ? X : 0.f;
		}
		return Picked.Add(V, Sum > 0.f && Mine / Sum >= Dominance);
	};
	TArray<FPolygonID> Move;
	TSet<FVertexID> MovedVertices;
	for (const FPolygonID P : Description->GetPolygonGroupPolygonIDs(Groups[0]))
	{
		const TArray<FVertexID> Vs = Description->GetPolygonVertices(P);
		bool bAll = Vs.Num() > 0;
		for (const FVertexID V : Vs)
		{
			bAll = bAll && IsPicked(V);
		}
		if (bAll)
		{
			Move.Add(P);
			MovedVertices.Append(Vs);
		}
	}
	if (Move.Num() == 0)
	{
		return Fail(TEXT("no polygon of the section has every vertex on the bones"));
	}
	const int32 Rebind = RebindTo.IsNone() ? INDEX_NONE : Skeleton.FindBoneIndex(RebindTo);
	if (!RebindTo.IsNone() && Rebind == INDEX_NONE)
	{
		return Fail(FString::Printf(TEXT("no bone %s to bind the moved vertices to"), *RebindTo.ToString()));
	}
	// A mesh description vertex is shared by every polygon around it, whatever its group: a moved vertex on the border
	// with a polygon that stays (in the section or any other) is also the staying geometry's. Rebinding it would bend
	// the body that stays, and leaving it would let the strap's border (its held rows, at the belt) ride the bones the
	// rebind takes it off. So it is split: the moved polygons get their own copy (every vertex and vertex instance
	// attribute copied, then rebound), and the original keeps its weights for the polygons that stay. The render data
	// already holds such a vertex once per section (the build splits vertices by section), so the split adds no seam
	// to the rest pose; only the skinning differs, which is the point.
	int32 BorderKeptBody = 0, BorderRebound = 0;      // the body-side copies: on their own bones, or on RebindTo
	TSet<FPolygonID> MoveSet;
	MoveSet.Append(Move);
	TSet<FVertexID> Border;
	if (Rebind != INDEX_NONE)
	{
		for (const FVertexID V : MovedVertices)
		{
			for (const FPolygonID P : Description->GetVertexConnectedPolygons(V))
			{
				if (!MoveSet.Contains(P))
				{
					Border.Add(V);
					break;
				}
			}
		}
	}
	{
		FScopedSkeletalMeshPostEditChange Rebuild(SkeletalMesh);
		SkeletalMesh->Modify();
		FSkeletalMaterial Added = Materials[SourceMaterial];
		Added.MaterialSlotName = Slot;
		Added.ImportedMaterialSlotName = Slot;
		Materials.Add(Added);
		SkeletalMesh->SetMaterials(Materials);
		const FPolygonGroupID NewGroup = Description->CreatePolygonGroup();
		SlotNames.Set(NewGroup, Slot);
		// the border vertices split off (above): a moved polygon with a corner on one is deleted and made again in the
		// new group on copies of those corners (CreatePolygon makes its edges and triangles); every other moved polygon
		// just changes group. Not SetPolygonVertexInstances: it re-adds the polygon to its group's index a second time
		// (MeshDescription.cpp 1634-1637, 1129-1131)
		TMap<FVertexID, FVertexID> Copies;
		TMap<FVertexInstanceID, FVertexInstanceID> InstanceCopies;
		for (const FVertexID V : Border)
		{
			Copies.Add(V, CopyVertex(*Description, V));
		}
		TArray<FEdgeID> OrphanEdges;
		TArray<FVertexInstanceID> OrphanInstances;
		for (const FPolygonID P : Move)
		{
			TArray<FVertexInstanceID> Corners = Description->GetPolygonVertexInstances(P);
			bool bChanged = false;
			for (FVertexInstanceID& I : Corners)
			{
				const FVertexID* To = Copies.Find(Description->GetVertexInstanceVertex(I));
				if (!To)
				{
					continue;
				}
				const FVertexInstanceID* Done = InstanceCopies.Find(I);
				I = Done ? *Done : InstanceCopies.Add(I, CopyVertexInstance(*Description, I, *To));
				bChanged = true;
			}
			if (bChanged)
			{
				Description->DeletePolygon(P, &OrphanEdges, &OrphanInstances);
				Description->CreatePolygon(NewGroup, Corners);
			}
			else
			{
				Description->SetPolygonPolygonGroup(P, NewGroup);
			}
		}
		// what only the deleted polygons used: their old corners on the border vertices, and edges no polygon has now
		for (const FVertexInstanceID I : OrphanInstances)
		{
			if (Description->IsVertexInstanceValid(I) && Description->GetVertexInstanceConnectedTriangleIDs(I).Num() == 0)
			{
				Description->DeleteVertexInstance(I);
			}
		}
		for (const FEdgeID E : OrphanEdges)
		{
			if (Description->IsEdgeValid(E) && Description->GetEdgeConnectedTriangleIDs(E).Num() == 0)
			{
				Description->DeleteEdge(E);
			}
		}
		// the moved vertices skinned wholly to RebindTo: a strap that becomes cloth must not ride the bones that drove it
		// (its held rows and the simulation's reference bone would follow their swing, ClothingAsset.cpp 1042-1130)
		if (Rebind != INDEX_NONE)
		{
			const UE::AnimationCore::FBoneWeight Whole((FBoneIndexType)Rebind, 1.0f);
			// every skin weight profile, the default and any alternate: an alternate left as it was would put the
			// strap back on its bones whenever that profile is in use
			bool bCount = true;
			for (const FName Profile : Attributes.GetSkinWeightProfileNames())
			{
				FSkinWeightsVertexAttributesRef ProfileWeights = Attributes.GetVertexSkinWeights(Profile);
				for (const FVertexID V : MovedVertices)
				{
					const FVertexID* Copy = Copies.Find(V);
					ProfileWeights.Set(Copy ? *Copy : V, TArrayView<const UE::AnimationCore::FBoneWeight>(&Whole, 1));
				}
				// the body's side of a split border vertex: its strap-bone influences removed (once the strap is
				// cloth nothing drives those bones on the body's behalf) and the rest renormalised, so a vertex the
				// body shares with a strap keeps the body's own bones; one with nothing else left goes wholly to
				// RebindTo, as every moved vertex did before the split
				for (const FVertexID V : Border)
				{
					const FVertexBoneWeights Old = ProfileWeights.Get(V);
					TArray<UE::AnimationCore::FBoneWeight> Kept;
					float Sum = 0.f;
					for (int32 k = 0; k < Old.Num(); ++k)
					{
						const int32 B = Old[k].GetBoneIndex();
						const float X = Old[k].GetWeight();
						if (X > 0.f && !(Skeleton.IsValidIndex(B) && Wanted.Contains(Skeleton.GetBoneName(B))))
						{
							Kept.Emplace((FBoneIndexType)B, X);
							Sum += X;
						}
					}
					if (Sum <= 0.f)
					{
						Kept.Reset();
						Kept.Add(Whole);
						BorderRebound += bCount ? 1 : 0;
					}
					else
					{
						for (UE::AnimationCore::FBoneWeight& W : Kept)
						{
							W.SetWeight(W.GetWeight() / Sum);
						}
						BorderKeptBody += bCount ? 1 : 0;
					}
					ProfileWeights.Set(V, TArrayView<const UE::AnimationCore::FBoneWeight>(Kept));
				}
				bCount = false;              // the counts are the default profile's (listed first)
			}
		}
		SkeletalMesh->CommitMeshDescription(0);
	}
	FinishBuild(SkeletalMesh);
	const int32 NewSection = SectionOfSlot(SkeletalMesh, Slot);
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), NewSection != INDEX_NONE);
	if (NewSection == INDEX_NONE)
	{
		Obj->SetStringField(TEXT("error"), TEXT("the rebuilt LOD 0 has no section with the new slot"));
	}
	Obj->SetStringField(TEXT("source_slot"), SourceSlot.ToString());
	Obj->SetStringField(TEXT("new_slot"), NewSlot);
	Obj->SetNumberField(TEXT("moved_polygons"), Move.Num());
	Obj->SetNumberField(TEXT("moved_vertices"), MovedVertices.Num());
	// moved vertices shared with a polygon that stays, each split into its own copy for the moved polygons (0 without a
	// rebind: nothing is reweighted then, so nothing is split)
	Obj->SetNumberField(TEXT("border_vertices_split"), Border.Num());
	// the body's side of those: how many kept influences off the strap bones (renormalised onto them), and how many
	// had none and went wholly to RebindTo (all of them on the strap bones before: as the code before the split did)
	Obj->SetNumberField(TEXT("border_body_kept"), BorderKeptBody);
	Obj->SetNumberField(TEXT("border_body_rebound"), BorderRebound);
	Obj->SetStringField(TEXT("rebound_to"), Rebind != INDEX_NONE ? RebindTo.ToString() : FString());
	Obj->SetNumberField(TEXT("new_section"), NewSection);
	const FSkeletalMeshModel* After = SkeletalMesh->GetImportedModel();
	Obj->SetNumberField(TEXT("sections"), After && After->LODModels.Num() ? After->LODModels[0].Sections.Num() : 0);
	return ToJson(Obj);
}

namespace
{
	/** A ribbon simulation mesh for a tube strap (Scripts/strap_ribbon.py derives it from the section's own rest
	    geometry): component-space reference-pose positions, triangles (three particle indices each) and each
	    particle's row along the strap from its attachment. */
	struct FRibbonMesh
	{
		TArray<FVector3f> Positions;
		TArray<uint32> Indices;
		TArray<int32> Rows;
	};

	/** How far a ribbon particle may be from the nearest particle of the section it replaces, and a section particle
	    from the nearest ribbon particle: a ribbon for another section or in another space is refused, not bound. */
	constexpr float RibbonReachCm = 10.f;

	/** The caller's arrays as a ribbon, or false with Why: whole triples, indices in range and each triangle of three
	    distinct particles with an area the factory would accept (ClothingAssetFactory.cpp 483-499: a cross product
	    of squared size at or under SMALL_NUMBER refuses the import; the binder refuses the same, ClothingMeshUtils.cpp
	    457-474), every particle on a triangle, one row per particle, at most 65535 particles (a binding addresses
	    its simulation triangle's corners as uint16, SkeletalMeshTypes.h FMeshToMeshVertData). */
	bool ReadRibbon(const TArray<float>& Xyz, const TArray<int32>& Triangles, const TArray<int32>& Rows,
	                FRibbonMesh& Out, FString& Why)
	{
		if (Xyz.Num() % 3 != 0 || Xyz.Num() < 12)
		{
			Why = FString::Printf(TEXT("the ribbon has %d coordinates (three per particle, at least four particles)"),
			                      Xyz.Num());
			return false;
		}
		const int32 Num = Xyz.Num() / 3;
		if (Num > 65535)
		{
			Why = FString::Printf(TEXT("the ribbon has %d particles (a binding addresses at most 65535)"), Num);
			return false;
		}
		if (Triangles.Num() % 3 != 0 || Triangles.Num() < 3)
		{
			Why = FString::Printf(TEXT("the ribbon has %d triangle indices (three per triangle)"), Triangles.Num());
			return false;
		}
		if (Rows.Num() != Num)
		{
			Why = FString::Printf(TEXT("%d rows for %d ribbon particles"), Rows.Num(), Num);
			return false;
		}
		Out.Positions.SetNumUninitialized(Num);
		for (int32 j = 0; j < Num; ++j)
		{
			const FVector3f P(Xyz[3 * j], Xyz[3 * j + 1], Xyz[3 * j + 2]);
			if (P.ContainsNaN())
			{
				Why = FString::Printf(TEXT("ribbon particle %d is not finite"), j);
				return false;
			}
			if (Rows[j] < 0 || Rows[j] >= Num)
			{
				Why = FString::Printf(TEXT("ribbon particle %d has row %d (rows run 0 .. %d)"), j, Rows[j], Num - 1);
				return false;
			}
			Out.Positions[j] = P;
		}
		// rows dense from 0: every row up to the last named carries a particle (the carry indexes rows directly)
		TArray<bool> RowSeen;
		RowSeen.Init(false, Num);
		int32 LastRow = 0;
		for (const int32 R : Rows)
		{
			RowSeen[R] = true;
			LastRow = FMath::Max(LastRow, R);
		}
		for (int32 R = 0; R <= LastRow; ++R)
		{
			if (!RowSeen[R])
			{
				Why = FString::Printf(TEXT("ribbon row %d has no particle (rows must run 0 .. %d without a gap)"), R,
				                      LastRow);
				return false;
			}
		}
		TArray<bool> Used;
		Used.Init(false, Num);
		Out.Indices.SetNumUninitialized(Triangles.Num());
		for (int32 t = 0; t < Triangles.Num(); t += 3)
		{
			const int32 A = Triangles[t], B = Triangles[t + 1], C = Triangles[t + 2];
			if (A < 0 || B < 0 || C < 0 || A >= Num || B >= Num || C >= Num || A == B || B == C || A == C)
			{
				Why = FString::Printf(TEXT("ribbon triangle %d (%d, %d, %d) is not three distinct particles"), t / 3, A, B,
				                      C);
				return false;
			}
			const FVector3f Cross = FVector3f::CrossProduct(Out.Positions[B] - Out.Positions[A],
			                                                Out.Positions[C] - Out.Positions[A]);
			if (Cross.SizeSquared() <= UE_SMALL_NUMBER)
			{
				Why = FString::Printf(TEXT("ribbon triangle %d is degenerate"), t / 3);
				return false;
			}
			Out.Indices[t] = (uint32)A;
			Out.Indices[t + 1] = (uint32)B;
			Out.Indices[t + 2] = (uint32)C;
			Used[A] = Used[B] = Used[C] = true;
		}
		const int32 Unused = (int32)Algo::Count(Used, false);
		if (Unused)
		{
			Why = FString::Printf(TEXT("%d ribbon particles are on no triangle"), Unused);
			return false;
		}
		Out.Rows = Rows;
		return true;
	}

	/** Replaces a factory-built cloth LOD's physical mesh (the section's own vertices, welded) by the ribbon, before it
	    is bound: binding embeds the section's render vertices in whatever physical mesh the LOD holds then
	    (UClothingAssetCommon::BindToSkeletalMesh, ClothingAsset.cpp 650-656), and so does every later rebind of a
	    rebuilt mesh (LODUtilities.cpp 3567). Each ribbon particle takes the skin weights and vertex colour of the
	    nearest section particle; each weight map (the physical mesh's and the LOD's painting masks) is carried by row:
	    a ribbon particle takes the mean over the section particles whose nearest ribbon particle is on its row, the
	    least for a max distance (a held particle stays held). A map whose size is not the section's particle count is
	    emptied (the physical map) or zeroed (a mask) when nothing is painted on it, and refuses the ribbon when
	    something is (it would be lost with the build reporting ok). Tethers and the self collision set are cleared; the caller
	    recomputes the cached data (inverse masses, influences, tethers) once the configs are in. */
	bool InstallRibbon(FClothLODDataCommon& Lod, const FRibbonMesh& Ribbon, const TSharedRef<FJsonObject>& Out,
	                   FString& Why)
	{
		FClothPhysicalMeshData& Mesh = Lod.PhysicalMeshData;
		const TArray<FVector3f> TubeVertices = Mesh.Vertices;
		const TArray<FClothVertBoneData> TubeBones = Mesh.BoneData;
#if WITH_EDITORONLY_DATA
		const TArray<FColor> TubeColors = Mesh.VertexColors;
#endif
		const TMap<uint32, FPointWeightMap> TubeMaps = Mesh.WeightMaps;
		const int32 MaxBoneWeights = Mesh.MaxBoneWeights;
		const int32 NumTube = TubeVertices.Num();
		const int32 Num = Ribbon.Positions.Num();
		if (NumTube == 0 || TubeBones.Num() != NumTube)
		{
			Why = FString::Printf(TEXT("the factory's physical mesh has %d particles and %d skin entries"), NumTube,
			                      TubeBones.Num());
			return false;
		}
		TArray<int32> NearestTube;
		NearestTube.Init(INDEX_NONE, Num);
		float FarRibbon = 0.f;
		for (int32 j = 0; j < Num; ++j)
		{
			float Best = TNumericLimits<float>::Max();
			for (int32 i = 0; i < NumTube; ++i)
			{
				const float D = FVector3f::DistSquared(Ribbon.Positions[j], TubeVertices[i]);
				if (D < Best)
				{
					Best = D;
					NearestTube[j] = i;
				}
			}
			FarRibbon = FMath::Max(FarRibbon, FMath::Sqrt(Best));
		}
		int32 NumRows = 0;
		for (const int32 R : Ribbon.Rows)
		{
			NumRows = FMath::Max(NumRows, R + 1);
		}
		TArray<TArray<int32>> TubeOfRow;
		TubeOfRow.SetNum(NumRows);
		float FarTube = 0.f;
		for (int32 i = 0; i < NumTube; ++i)
		{
			float Best = TNumericLimits<float>::Max();
			int32 Nearest = 0;
			for (int32 j = 0; j < Num; ++j)
			{
				const float D = FVector3f::DistSquared(Ribbon.Positions[j], TubeVertices[i]);
				if (D < Best)
				{
					Best = D;
					Nearest = j;
				}
			}
			TubeOfRow[Ribbon.Rows[Nearest]].Add(i);
			FarTube = FMath::Max(FarTube, FMath::Sqrt(Best));
		}
		if (FarRibbon > RibbonReachCm || FarTube > RibbonReachCm)
		{
			Why = FString::Printf(TEXT("the ribbon does not lie on the section: a ribbon particle %.2f cm and a section "
			                           "particle %.2f cm from the other's nearest (at most %.0f)"), FarRibbon, FarTube,
			                      RibbonReachCm);
			return false;
		}
		const auto Carry = [&](const TArray<float>& From, bool bLeast, TArray<float>& To)
		{
			To.SetNumUninitialized(Num);
			for (int32 j = 0; j < Num; ++j)
			{
				const TArray<int32>& Members = TubeOfRow[Ribbon.Rows[j]];
				if (Members.Num() == 0)
				{
					To[j] = From[NearestTube[j]];
					continue;
				}
				float Sum = 0.f, Least = TNumericLimits<float>::Max();
				for (const int32 i : Members)
				{
					Sum += From[i];
					Least = FMath::Min(Least, From[i]);
				}
				To[j] = bLeast ? Least : Sum / (float)Members.Num();
			}
		};
		Mesh.Reset(Num, Ribbon.Indices.Num());
		Mesh.Vertices = Ribbon.Positions;
		Mesh.Indices = Ribbon.Indices;
		TArray<FVector3f> Sum;
		Sum.Init(FVector3f::ZeroVector, Num);
		// the engine's own sign for a physical mesh's averaged normals, (P2 - P0) x (P1 - P0)
		// (ClothingMeshUtils.cpp 192, ClothMeshDesc::ComputeAveragedNormals); binding recomputes its own from the
		// positions (ClothingAsset.cpp 651), these are what the simulation skins (a backstop's direction)
		for (int32 t = 0; t < Ribbon.Indices.Num(); t += 3)
		{
			const uint32 A = Ribbon.Indices[t], B = Ribbon.Indices[t + 1], C = Ribbon.Indices[t + 2];
			FVector3f N = FVector3f::CrossProduct(Ribbon.Positions[C] - Ribbon.Positions[A],
			                                      Ribbon.Positions[B] - Ribbon.Positions[A]);
			if (N.Normalize())
			{
				Sum[A] += N;
				Sum[B] += N;
				Sum[C] += N;
			}
		}
		for (int32 j = 0; j < Num; ++j)
		{
			// a particle whose triangles' normals cancel (or that no triangle uses) takes the engine's fallback, +X
			// (ClothingMeshUtils.cpp 201-207), never a zero normal
			FVector3f N = Sum[j];
			Mesh.Normals[j] = N.Normalize() ? N : FVector3f::XAxisVector;
			Mesh.BoneData[j] = TubeBones[NearestTube[j]];
#if WITH_EDITORONLY_DATA
			if (TubeColors.IsValidIndex(NearestTube[j]))
			{
				Mesh.VertexColors[j] = TubeColors[NearestTube[j]];
			}
#endif
		}
		Mesh.MaxBoneWeights = MaxBoneWeights;
		// A map or mask that is not one value per section particle cannot be carried onto the ribbon. One that holds
		// nothing painted (empty, or all zero) loses nothing and is reset; one with a painted value is refused: dropped
		// silently it would change what simulates (a max distance map emptied is a strap held everywhere) while the
		// build still reported ok
		const auto Painted = [](const TArray<float>& Values)
		{
			return Values.ContainsByPredicate([](const float X) { return X != 0.f; });
		};
		const uint32 MaxDistanceKey = (uint32)EWeightMapTargetCommon::MaxDistance;
		int32 MapsCarried = 0, MapsReset = 0;
		for (const TPair<uint32, FPointWeightMap>& Pair : TubeMaps)
		{
			if (Pair.Value.Num() != NumTube && Painted(Pair.Value.Values))
			{
				Why = FString::Printf(TEXT("the section's weight map %u has %d values for %d particles and is painted: it "
				                           "cannot be carried onto the ribbon"), Pair.Key, Pair.Value.Num(), NumTube);
				return false;
			}
		}
#if WITH_EDITORONLY_DATA
		for (const FPointWeightMap& Mask : Lod.PointWeightMaps)
		{
			if (Mask.Num() != NumTube && Painted(Mask.Values))
			{
				Why = FString::Printf(TEXT("the section's painted mask (target %u) has %d values for %d particles: it "
				                           "cannot be carried onto the ribbon"), (uint32)Mask.CurrentTarget, Mask.Num(),
				                      NumTube);
				return false;
			}
		}
#endif
		for (const TPair<uint32, FPointWeightMap>& Pair : TubeMaps)
		{
			FPointWeightMap& Map = Mesh.FindOrAddWeightMap(Pair.Key);
			Map = Pair.Value;
			if (Pair.Value.Num() == NumTube)
			{
				Carry(Pair.Value.Values, Pair.Key == MaxDistanceKey, Map.Values);
				++MapsCarried;
			}
			else if (Pair.Value.Num())
			{
				// zeros on every ribbon particle, not emptied: an empty max distance map binds as all cloth, a zero one
				// as all skinned (ClothingMeshUtils.cpp 1165-1168, 1192-1198)
				Map.Values.Init(0.f, Num);
				++MapsReset;
			}
		}
		int32 MasksCarried = 0, MasksReset = 0;
#if WITH_EDITORONLY_DATA
		for (FPointWeightMap& Mask : Lod.PointWeightMaps)
		{
			if (Mask.Num() == NumTube)
			{
				TArray<float> Values;
				Carry(Mask.Values, Mask.CurrentTarget == (uint8)EWeightMapTargetCommon::MaxDistance, Values);
				Mask.Values = MoveTemp(Values);
				++MasksCarried;
			}
			else
			{
				Mask.Values.Init(0.f, Num);
				++MasksReset;
			}
		}
#endif
		Mesh.EuclideanTethers = FClothTetherData();
		Mesh.GeodesicTethers = FClothTetherData();
		int32 EmptyRows = 0;
		for (const TArray<int32>& Members : TubeOfRow)
		{
			EmptyRows += Members.Num() == 0 ? 1 : 0;
		}
		Out->SetNumberField(TEXT("particles"), Num);
		Out->SetNumberField(TEXT("triangles"), Ribbon.Indices.Num() / 3);
		Out->SetNumberField(TEXT("rows"), NumRows);
		Out->SetNumberField(TEXT("rows_without_section_particles"), EmptyRows);
		Out->SetNumberField(TEXT("section_particles"), NumTube);
		Out->SetNumberField(TEXT("ribbon_to_section_cm"), FarRibbon);
		Out->SetNumberField(TEXT("section_to_ribbon_cm"), FarTube);
		Out->SetNumberField(TEXT("maps_carried"), MapsCarried);
		// maps and masks of another size with nothing painted, reset (a painted one refuses the ribbon above)
		Out->SetNumberField(TEXT("maps_reset_unpainted"), MapsReset);
		Out->SetNumberField(TEXT("masks_carried"), MasksCarried);
		Out->SetNumberField(TEXT("masks_reset_unpainted"), MasksReset);
		return true;
	}

	/** The section's binding as built: per render vertex its simulation triangle's barycentric coordinates and its
	    distance along the interpolated normal (ClothingMeshUtils.cpp 476-483), read back from the section. */
	TSharedRef<FJsonObject> DescribeBinding(const FSkelMeshSection& Section)
	{
		const TSharedRef<FJsonObject> O = MakeShared<FJsonObject>();
		const TArray<FMeshToMeshVertData>* Map = Section.ClothMappingDataLODs.Num() ? &Section.ClothMappingDataLODs[0]
		                                                                             : nullptr;
		int32 Outside = 0, Static = 0;
		float MaxDist = 0.f;
		if (Map)
		{
			for (const FMeshToMeshVertData& V : *Map)
			{
				const FVector4f& B = V.PositionBaryCoordsAndDist;
				MaxDist = FMath::Max(MaxDist, FMath::Abs(B.W));
				const float Z = 1.f - B.X - B.Y;
				Outside += (B.X < -0.01f || B.Y < -0.01f || Z < -0.01f) ? 1 : 0;
				Static += V.SourceMeshVertIndices[3] == 0xFFFF ? 1 : 0;
			}
		}
		O->SetNumberField(TEXT("render_vertices"), Section.SoftVertices.Num());
		O->SetNumberField(TEXT("mapped"), Map ? Map->Num() : 0);
		O->SetNumberField(TEXT("max_offset_cm"), MaxDist);
		O->SetNumberField(TEXT("outside_triangle"), Outside);
		O->SetNumberField(TEXT("own_skin"), Static);
		return O;
	}
}

/** A clothing asset this build added and then refused, taken off the mesh again as the editor's own delete does
    (SClothAssetSelector.cpp 304-342): unbound from every section, out of the mesh's array, renamed into the transient
    package so its name is free for a retry (the asset is the mesh's subobject by that name), the sections' asset
    indices above it shifted down, and marked garbage. Without it every retry fails "already has a clothing asset". */
static void DropClothingAsset(USkeletalMesh* SkeletalMesh, UClothingAssetCommon* Asset)
{
	int32 AssetIndex = INDEX_NONE;
	if (!Asset || !SkeletalMesh->GetMeshClothingAssets().Find(Asset, AssetIndex))
	{
		return;
	}
	SkeletalMesh->Modify();
	Asset->Modify();
	{
		FScopedSkeletalMeshPostEditChange Rebuild(SkeletalMesh);
		SkeletalMesh->PreEditChange(nullptr);
		Asset->UnbindFromSkeletalMesh(SkeletalMesh, INDEX_NONE, INDEX_NONE);
		SkeletalMesh->GetMeshClothingAssets().RemoveAt(AssetIndex);
		Asset->Rename(nullptr, GetTransientPackage(), REN_DontCreateRedirectors);
		if (FSkeletalMeshModel* Model = SkeletalMesh->GetImportedModel())
		{
			for (FSkeletalMeshLODModel& Lod : Model->LODModels)
			{
				for (FSkelMeshSection& Section : Lod.Sections)
				{
					if (Section.CorrespondClothAssetIndex > AssetIndex)
					{
						--Section.CorrespondClothAssetIndex;
						if (FSkelMeshSourceSectionUserData* User = Lod.UserSectionsData.Find(Section.OriginalDataSectionIndex))
						{
							User->CorrespondClothAssetIndex = Section.CorrespondClothAssetIndex;
						}
					}
				}
			}
		}
	}
	Asset->MarkAsGarbage();
	FinishBuild(SkeletalMesh);
}

/** CreateSectionCloth, and CreateRibbonCloth when Ribbon is given: the ribbon replaces the factory's physical mesh
    before the configs and the binding. */
static FString MakeSectionCloth(USkeletalMesh* SkeletalMesh, int32 SectionIndex, const FString& AssetName,
                                const FString& ConfigsFrom, float ThicknessCm, const FRibbonMesh* Ribbon)
{
	FString Why;
	if (!ProjectOwned(SkeletalMesh, Why))
	{
		return Fail(Why);
	}
	FinishBuild(SkeletalMesh);
	const FSkeletalMeshModel* Model = SkeletalMesh->GetImportedModel();
	if (!Model || !Model->LODModels.Num() || !Model->LODModels[0].Sections.IsValidIndex(SectionIndex))
	{
		return Fail(FString::Printf(TEXT("no LOD 0 section %d"), SectionIndex));
	}
	if (Model->LODModels[0].Sections[SectionIndex].HasClothingData())
	{
		return Fail(TEXT("the section already carries a clothing asset (binding would unbind it first)"));
	}
	const UClothingAssetCommon* Source = nullptr;
	for (UClothingAssetBase* Base : SkeletalMesh->GetMeshClothingAssets())
	{
		if (Base && Base->GetName() == AssetName)
		{
			return Fail(FString::Printf(TEXT("the mesh already has a clothing asset %s"), *AssetName));
		}
		if (Base && !ConfigsFrom.IsEmpty() && Base->GetName() == ConfigsFrom)
		{
			Source = Cast<UClothingAssetCommon>(Base);
		}
	}
	// ConfigsFrom empty: a mesh with no clothing asset to copy from keeps the engine's default configs, which
	// PostUpdateAllAssets below adds (UClothingAssetCommon::AddClothConfigs, ClothingAsset.cpp 1420-1445, 1573-1576).
	// A name that is not on the mesh is still refused (a typo must not silently fall back to the defaults).
	if (!Source && !ConfigsFrom.IsEmpty())
	{
		return Fail(FString::Printf(TEXT("no clothing asset %s to copy the configs from"), *ConfigsFrom));
	}
	UE_LOG(LogTemp, Display, TEXT("CreateSectionCloth %s: configs %s"), *AssetName,
	       Source ? *FString::Printf(TEXT("copied from %s"), *ConfigsFrom) : TEXT("the engine's defaults (no source asset)"));
	// the legacy factory by class: the module's default is a console-variable choice among registered providers
	// (ClothingSystemEditorInterfaceModule.cpp 46-65), and another provider makes another asset class
	UClothingAssetFactoryBase* Factory = nullptr;
	FClothingSystemEditorInterfaceModule& Module =
		FModuleManager::LoadModuleChecked<FClothingSystemEditorInterfaceModule>(TEXT("ClothingSystemEditorInterface"));
	for (UClothingAssetFactoryBase* F : Module.GetClothingAssetFactories())
	{
		Factory = !Factory && F && F->GetClass()->GetName() == TEXT("ClothingAssetFactory") ? F : Factory;
	}
	if (!Factory)
	{
		return Fail(TEXT("the legacy ClothingAssetFactory is not registered"));
	}
	FSkeletalMeshClothBuildParams Params;
	Params.AssetName = AssetName;
	Params.LodIndex = 0;
	Params.SourceSection = SectionIndex;
	Params.bRemoveFromMesh = false;
	UClothingAssetCommon* Asset = nullptr;
	FString Refused;                                   // a refusal after the asset is on the mesh: it is taken off again
	const TSharedRef<FJsonObject> RibbonObj = MakeShared<FJsonObject>();
	{
		FScopedSkeletalMeshPostEditChange Rebuild(SkeletalMesh);
		SkeletalMesh->Modify();
		Asset = Cast<UClothingAssetCommon>(Factory->CreateFromSkeletalMesh(SkeletalMesh, Params));
		if (!Asset)
		{
			return Fail(TEXT("the factory made no clothing asset (a degenerate welded triangle refuses it: see the log)"));
		}
		if (Ribbon)
		{
			// the section's own physical mesh (a closed tube) replaced by the ribbon on its mid-surface before anything
			// reads it: the factory has made the asset's bone names (UsedBoneNames, ClothingAssetFactory.cpp 446-463),
			// which the ribbon's skin weights index as the section's did
			if (!Asset->LodData.IsValidIndex(0) || !InstallRibbon(Asset->LodData[0], *Ribbon, RibbonObj, Why))
			{
				// not on the mesh's array yet, but its subobject by AssetName: renamed away so a retry can take the name
				Asset->Rename(nullptr, GetTransientPackage(), REN_DontCreateRedirectors);
				Asset->MarkAsGarbage();
				return Fail(TEXT("ribbon refused: ") + (Why.IsEmpty() ? FString(TEXT("the asset has no LOD 0")) : Why));
			}
		}
		SkeletalMesh->AddClothingAsset(Asset);
		// the per-cloth configs copied (owned by the new asset); the shared ones (the solver's, one object per mesh:
		// Chaos checks every cloth of a component runs the first one's by pointer, ChaosClothingSimulation.cpp 379)
		// left to the engine's propagation, which re-points this asset at the mesh's own (ClothingAsset.cpp 1500-1570)
		static const TMap<FName, TObjectPtr<UClothConfigBase>> NoConfigs;   // no source: the defaults alone
		const TMap<FName, TObjectPtr<UClothConfigBase>>& SourceConfigs = Source ? Source->ClothConfigs : NoConfigs;
		for (const TPair<FName, TObjectPtr<UClothConfigBase>>& Pair : SourceConfigs)
		{
			if (Pair.Value && !Cast<UClothSharedConfigCommon>(Pair.Value.Get()))
			{
				Asset->ClothConfigs.Add(Pair.Key, DuplicateObject<UClothConfigBase>(Pair.Value.Get(), Asset));
			}
		}
		Asset->PostUpdateAllAssets();
		for (const TPair<FName, TObjectPtr<UClothConfigBase>>& Pair : SourceConfigs)
		{
			const TObjectPtr<UClothConfigBase>* Mine = Asset->ClothConfigs.Find(Pair.Key);
			if (Refused.IsEmpty() && Cast<UClothSharedConfigCommon>(Pair.Value.Get()) && (!Mine || *Mine != Pair.Value))
			{
				Refused = FString::Printf(TEXT("the shared config %s is not the one %s runs"), *Pair.Key.ToString(),
				                          *ConfigsFrom);
			}
		}
		for (const TPair<FName, TObjectPtr<UClothConfigBase>>& Pair : Asset->ClothConfigs)
		{
			if (UChaosClothConfig* Chaos = Refused.IsEmpty() ? Cast<UChaosClothConfig>(Pair.Value.Get()) : nullptr)
			{
				Chaos->bUseSelfCollisions = false;
				// the sphere self collision too: its vertex set is built once from the max distances, all 0 here
				// (ClothPhysicalMeshData.cpp 96-148), and the paint that follows does not rebuild it
				Chaos->bUseSelfCollisionSpheres = false;
				if (ThicknessCm > 0.f)
				{
					Chaos->CollisionThickness = ThicknessCm;
				}
			}
		}
		if (Ribbon && Refused.IsEmpty())
		{
			// the cached data each config asks for (influence counts; tethers when the config runs them; Chaos sets
			// its masses itself when the cloth is added) rebuilt on the ribbon with the configs now in place
			// (ClothingAsset.cpp 1594-1673: the factory ran it on the section before any config was copied)
			Asset->InvalidateFlaggedCachedData(EClothingCachedDataFlagsCommon::All);
		}
	}
	FinishBuild(SkeletalMesh);
	if (!Refused.IsEmpty())
	{
		DropClothingAsset(SkeletalMesh, Asset);
		return Fail(Refused + TEXT(" (the clothing asset it made was taken off the mesh again)"));
	}
	FString BindError;
	if (!FSkeletalMeshClothingSystemUtilities::AssignClothingToSection(SkeletalMesh, Asset, 0, SectionIndex, 0, &BindError))
	{
		DropClothingAsset(SkeletalMesh, Asset);
		return Fail(TEXT("bind failed: ") + BindError + TEXT(" (the clothing asset it made was taken off the mesh again)"));
	}
	FinishBuild(SkeletalMesh);
	TArray<TSharedPtr<FJsonValue>> Configs;
	float Thickness = 0.f;
	for (const TPair<FName, TObjectPtr<UClothConfigBase>>& Pair : Asset->ClothConfigs)
	{
		Configs.Add(MakeShared<FJsonValueString>(Pair.Value ? Pair.Value->GetClass()->GetName() : FString()));
		if (const UChaosClothConfig* Chaos = Cast<UChaosClothConfig>(Pair.Value.Get()))
		{
			Thickness = Chaos->CollisionThickness;
		}
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetStringField(TEXT("asset"), Asset->GetName());
	Obj->SetNumberField(TEXT("section"), SectionIndex);
	Obj->SetNumberField(TEXT("particles"), Asset->LodData.Num() ? Asset->LodData[0].PhysicalMeshData.Vertices.Num() : 0);
	Obj->SetArrayField(TEXT("configs"), Configs);
	Obj->SetStringField(TEXT("configs_from"), Source ? ConfigsFrom : FString(TEXT("engine defaults")));
	Obj->SetNumberField(TEXT("thickness_cm"), Thickness);
	if (Ribbon)
	{
		// the section's render vertices as bound to the ribbon: how far off it they ride (half the tube's thickness
		// expected) and how many keep their own skin (all three particles held)
		const FSkeletalMeshModel* Built = SkeletalMesh->GetImportedModel();
		if (Built && Built->LODModels.Num() && Built->LODModels[0].Sections.IsValidIndex(SectionIndex))
		{
			RibbonObj->SetObjectField(TEXT("binding"), DescribeBinding(Built->LODModels[0].Sections[SectionIndex]));
		}
		Obj->SetObjectField(TEXT("ribbon"), RibbonObj);
	}
	return ToJson(Obj);
}

FString UHeroDynamicsTools::CreateSectionCloth(USkeletalMesh* SkeletalMesh, int32 SectionIndex, const FString& AssetName,
                                               const FString& ConfigsFrom, float ThicknessCm)
{
	return MakeSectionCloth(SkeletalMesh, SectionIndex, AssetName, ConfigsFrom, ThicknessCm, nullptr);
}

FString UHeroDynamicsTools::CreateRibbonCloth(USkeletalMesh* SkeletalMesh, int32 SectionIndex, const FString& AssetName,
                                              const FString& ConfigsFrom, float ThicknessCm,
                                              const TArray<float>& RibbonXyz, const TArray<int32>& RibbonTriangles,
                                              const TArray<int32>& RibbonRows)
{
	FRibbonMesh Ribbon;
	FString Why;
	if (!ReadRibbon(RibbonXyz, RibbonTriangles, RibbonRows, Ribbon, Why))
	{
		return Fail(TEXT("ribbon refused: ") + Why);
	}
	return MakeSectionCloth(SkeletalMesh, SectionIndex, AssetName, ConfigsFrom, ThicknessCm, &Ribbon);
}

namespace
{
	/** One clothing asset's own collision bodies as the solver gets them: the asset's PhysicsAsset through the engine's
	    own extraction with the reference skeleton of the mesh that owns the asset (ChaosClothingSimulation.cpp 396-399:
	    the collider is made with the asset's outer mesh's skeleton; the cloth's bone transforms are indexed the same,
	    ClothingSimulation.cpp FillBoneTransforms). A shape is mapped when its body's bone is on that skeleton
	    (GetMappedBoneIndex, ChaosClothingSimulationCollider.cpp 63-65); an unmapped one is placed by its base transform
	    alone, fixed in component space (455-458). */
	TSharedRef<FJsonObject> DescribeOwnBodies(const UClothingAssetCommon* Asset)
	{
		const TSharedRef<FJsonObject> O = MakeShared<FJsonObject>();
		O->SetStringField(TEXT("name"), Asset->GetName());
		const UPhysicsAsset* PA = Asset->PhysicsAsset;
		O->SetStringField(TEXT("physics_asset"), PA ? PA->GetPathName() : FString());
		const USkeletalMesh* OuterMesh = Cast<USkeletalMesh>(Asset->GetOuter());
		int32 Bodies = 0, MappedBodies = 0;
		TArray<TSharedPtr<FJsonValue>> Unmapped;
		if (PA)
		{
			for (const USkeletalBodySetup* Body : PA->SkeletalBodySetups)
			{
				if (!Body)
				{
					continue;
				}
				++Bodies;
				const bool bMapped = OuterMesh && OuterMesh->GetRefSkeleton().FindBoneIndex(Body->BoneName) != INDEX_NONE;
				MappedBodies += bMapped ? 1 : 0;
				if (!bMapped)
				{
					Unmapped.Add(MakeShared<FJsonValueString>(Body->BoneName.ToString()));
				}
			}
		}
		FClothCollisionData Data;
		Chaos::FClothCollisionDataExtended Extended;
		TArray<int32> UsedBoneIndices, UsedSubBoneIndices;
		if (PA && OuterMesh)
		{
			// the defaults the collider's Add passes (ChaosClothingSimulationCollider.cpp 896): every element kind, a
			// body with a missing bone kept (with no bone)
			Chaos::FClothingSimulationCollider::ExtractPhysicsAssetCollision(PA, &OuterMesh->GetRefSkeleton(), Data, Extended,
			                                                                 UsedBoneIndices, UsedSubBoneIndices);
		}
		const auto Mapped = [&UsedBoneIndices](int32 BoneIndex)
		{
			return UsedBoneIndices.IsValidIndex(BoneIndex) && UsedBoneIndices[BoneIndex] != INDEX_NONE;
		};
		TSet<int32> CapsuleEnds;
		int32 MappedShapes = 0;
		for (const FClothCollisionPrim_SphereConnection& C : Data.SphereConnections)
		{
			CapsuleEnds.Add(C.SphereIndices[0]);
			CapsuleEnds.Add(C.SphereIndices[1]);
			MappedShapes += Data.Spheres.IsValidIndex(C.SphereIndices[0]) && Mapped(Data.Spheres[C.SphereIndices[0]].BoneIndex)
				? 1 : 0;
		}
		int32 Spheres = 0;
		for (int32 i = 0; i < Data.Spheres.Num(); ++i)
		{
			if (!CapsuleEnds.Contains(i))
			{
				++Spheres;
				MappedShapes += Mapped(Data.Spheres[i].BoneIndex) ? 1 : 0;
			}
		}
		for (const FClothCollisionPrim_Box& B : Data.Boxes)
		{
			MappedShapes += Mapped(B.BoneIndex) ? 1 : 0;
		}
		for (const FClothCollisionPrim_Convex& C : Data.Convexes)
		{
			MappedShapes += Mapped(C.BoneIndex) ? 1 : 0;
		}
		for (const FClothCollisionPrim_ExtrudedTaperedCapsule& E : Data.ExtrudedTaperedCapsules)
		{
			MappedShapes += Mapped(E.BoneIndex) ? 1 : 0;
		}
		const int32 Shapes = Data.SphereConnections.Num() + Spheres + Data.Boxes.Num() + Data.Convexes.Num()
			+ Data.ExtrudedTaperedCapsules.Num();
		O->SetNumberField(TEXT("bodies"), Bodies);
		O->SetNumberField(TEXT("mapped_bodies"), MappedBodies);
		O->SetArrayField(TEXT("unmapped"), Unmapped);
		O->SetNumberField(TEXT("shapes"), Shapes);
		O->SetNumberField(TEXT("mapped_shapes"), MappedShapes);
		O->SetNumberField(TEXT("capsules"), Data.SphereConnections.Num());
		O->SetNumberField(TEXT("spheres"), Spheres);
		O->SetNumberField(TEXT("boxes"), Data.Boxes.Num());
		O->SetNumberField(TEXT("convexes"), Data.Convexes.Num());
		O->SetNumberField(TEXT("extruded"), Data.ExtrudedTaperedCapsules.Num());
		O->SetNumberField(TEXT("level_sets"), Extended.LevelSets.Num() + Extended.SkinnedLevelSets.Num()
			+ Extended.MLLevelSets.Num() + Extended.SkinnedTriangleMeshes.Num());
		return O;
	}
}

FString UHeroDynamicsTools::ClothCollisionBodies(USkeletalMesh* SkeletalMesh)
{
	if (!SkeletalMesh)
	{
		return Fail(TEXT("no skeletal mesh"));
	}
	TArray<TSharedPtr<FJsonValue>> Assets;
	for (UClothingAssetBase* Base : SkeletalMesh->GetMeshClothingAssets())
	{
		if (const UClothingAssetCommon* Asset = Cast<UClothingAssetCommon>(Base))
		{
			Assets.Add(MakeShared<FJsonValueObject>(DescribeOwnBodies(Asset)));
		}
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetStringField(TEXT("mesh"), SkeletalMesh->GetPathName());
	Obj->SetArrayField(TEXT("assets"), Assets);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::SetClothBendingElements(USkeletalMesh* SkeletalMesh, const TArray<FString>& AssetNames,
                                                    bool bUseElements, float Stiffness, float FlatnessRatio,
                                                    float BucklingRatio, float BucklingStiffness)
{
	FString Why;
	if (!ProjectOwned(SkeletalMesh, Why))
	{
		return Fail(Why);
	}
	if (GEditor && GEditor->PlayWorld)
	{
		return Fail(TEXT("refused: a play session is running (its cloth was built from the configs as they were)"));
	}
	if (AssetNames.Num() == 0)
	{
		return Fail(TEXT("no clothing asset named"));
	}
	for (const float V : {Stiffness, FlatnessRatio, BucklingRatio, BucklingStiffness})
	{
		if (!FMath::IsFinite(V) || V < 0.f || V > 1.f)
		{
			return Fail(FString::Printf(TEXT("a bending value %f is outside 0..1 (UChaosClothConfig's ClampMin / ClampMax)"),
			                            V));
		}
	}
	TArray<UChaosClothConfig*> Targets;
	TArray<FString> TargetNames;
	for (const FString& Name : AssetNames)
	{
		UClothingAssetCommon* Found = nullptr;
		for (UClothingAssetBase* Base : SkeletalMesh->GetMeshClothingAssets())
		{
			Found = !Found && Base && Base->GetName() == Name ? Cast<UClothingAssetCommon>(Base) : Found;
		}
		if (!Found)
		{
			return Fail(FString::Printf(TEXT("the mesh has no clothing asset %s"), *Name));
		}
		UChaosClothConfig* Config = nullptr;
		for (const TPair<FName, TObjectPtr<UClothConfigBase>>& Pair : Found->ClothConfigs)
		{
			Config = Config ? Config : Cast<UChaosClothConfig>(Pair.Value.Get());
		}
		if (!Config)
		{
			return Fail(FString::Printf(TEXT("clothing asset %s has no Chaos config"), *Name));
		}
		Targets.Add(Config);
		TargetNames.Add(Name);
	}
	// the per-cloth config the simulation builds its constraints from when the cloth is added: bending elements
	// (FPBDBendingConstraints on every edge two triangles share, a dihedral angle against its rest angle) in place of the
	// cross-edge distance springs, with the rest angles scaled by 1 - flatness (ChaosClothingSimulationConfig.cpp
	// 92-114, PBDBendingConstraintsBase.cpp 44-81). Low and High alike: without a weight map only Low is read, with one
	// the two are interpolated (ChaosClothConfig.h 141-174). No runtime setter writes the element stiffness
	// (ChaosClothingSimulationInteractor.cpp 69-86): it is the build's
	const TSharedRef<FJsonObject> Assets = MakeShared<FJsonObject>();
	for (int32 i = 0; i < Targets.Num(); ++i)
	{
		UChaosClothConfig* C = Targets[i];
		const TSharedRef<FJsonObject> Before = MakeShared<FJsonObject>();
		Before->SetBoolField(TEXT("use_bending_elements"), C->bUseBendingElements);
		Before->SetNumberField(TEXT("bending_stiffness_low"), C->BendingStiffnessWeighted.Low);
		Before->SetNumberField(TEXT("flatness_low"), C->FlatnessRatio.Low);
		C->Modify();
		C->bUseBendingElements = bUseElements;
		C->BendingStiffnessWeighted.Low = C->BendingStiffnessWeighted.High = Stiffness;
		C->FlatnessRatio.Low = C->FlatnessRatio.High = FlatnessRatio;
		C->BucklingRatio = BucklingRatio;
		C->BucklingStiffnessWeighted.Low = C->BucklingStiffnessWeighted.High = BucklingStiffness;
		const TSharedRef<FJsonObject> A = MakeShared<FJsonObject>();
		A->SetObjectField(TEXT("before"), Before);
		A->SetBoolField(TEXT("use_bending_elements"), C->bUseBendingElements);
		A->SetNumberField(TEXT("bending_stiffness"), C->BendingStiffnessWeighted.Low);
		A->SetNumberField(TEXT("flatness_ratio"), C->FlatnessRatio.Low);
		A->SetNumberField(TEXT("buckling_ratio"), C->BucklingRatio);
		A->SetNumberField(TEXT("buckling_stiffness"), C->BucklingStiffnessWeighted.Low);
		Assets->SetObjectField(TargetNames[i], A);
	}
	SkeletalMesh->GetOutermost()->MarkPackageDirty();
	// the cloth of every component drawing the mesh rebuilt from the edited configs (as SetClothingPhysicsAsset)
	for (TObjectIterator<USkeletalMeshComponent> It; It; ++It)
	{
		USkeletalMeshComponent* Component = *It;
		if (Component && !Component->IsTemplate() && Component->IsRegistered()
			&& Component->GetSkeletalMeshAsset() == SkeletalMesh)
		{
			FComponentReregisterContext Context(Component);
		}
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetObjectField(TEXT("assets"), Assets);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::SetClothingPhysicsAsset(USkeletalMesh* SkeletalMesh, const TArray<FString>& AssetNames,
                                                    UPhysicsAsset* PhysicsAsset, bool bSave)
{
	FString Why;
	if (!ProjectOwned(SkeletalMesh, Why))
	{
		return Fail(Why);
	}
	if (GEditor && GEditor->PlayWorld)
	{
		return Fail(TEXT("refused: a play session is running (its cloth was built from the asset as it was)"));
	}
	if (AssetNames.Num() == 0)
	{
		return Fail(TEXT("no clothing asset named"));
	}
	TArray<UClothingAssetCommon*> Targets;
	for (const FString& Name : AssetNames)
	{
		UClothingAssetCommon* Found = nullptr;
		for (UClothingAssetBase* Base : SkeletalMesh->GetMeshClothingAssets())
		{
			Found = !Found && Base && Base->GetName() == Name ? Cast<UClothingAssetCommon>(Base) : Found;
		}
		if (!Found)
		{
			return Fail(FString::Printf(TEXT("the mesh has no clothing asset %s"), *Name));
		}
		Targets.AddUnique(Found);
	}
	const TSharedRef<FJsonObject> Before = MakeShared<FJsonObject>();
	bool bChanged = false;
	for (UClothingAssetCommon* Asset : Targets)
	{
		Before->SetStringField(Asset->GetName(), Asset->PhysicsAsset ? Asset->PhysicsAsset->GetPathName() : FString());
		if (Asset->PhysicsAsset == PhysicsAsset)
		{
			continue;                    // already so: no change to record, and no cloth (or ride on it) torn down
		}
		// recorded either way: an unsaved change is still a change to the loaded asset (undo, and the editor's own
		// unsaved-changes list, must see it; a later save must not miss it)
		Asset->Modify();
		Asset->PhysicsAsset = PhysicsAsset;
		bChanged = true;
	}
	if (bChanged)
	{
		SkeletalMesh->GetOutermost()->MarkPackageDirty();
	}
	// the cloth of every component drawing the mesh rebuilt with the new colliders: they are made when the simulation
	// is created (ChaosClothingSimulation.cpp 395-402); the asset's own property-change path re-registers the same way
	// (UClothingAssetCommon::ReregisterComponentsUsingClothing, ClothingAsset.cpp 835-850, private)
	for (TObjectIterator<USkeletalMeshComponent> It; It && bChanged; ++It)
	{
		USkeletalMeshComponent* Component = *It;
		if (Component && !Component->IsTemplate() && Component->IsRegistered()
			&& Component->GetSkeletalMeshAsset() == SkeletalMesh)
		{
			FComponentReregisterContext Context(Component);
		}
	}
	bool bSaved = false;
	if (bSave)
	{
		UPackage* Package = SkeletalMesh->GetOutermost();
		bSaved = UEditorLoadingAndSavingUtils::SavePackages({Package}, false);
		if (!bSaved)
		{
			return Fail(FString::Printf(TEXT("could not save %s"), *Package->GetName()));
		}
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetObjectField(TEXT("before"), Before);
	Obj->SetStringField(TEXT("physics_asset"), PhysicsAsset ? PhysicsAsset->GetPathName() : FString());
	Obj->SetBoolField(TEXT("saved"), bSaved);
	TSharedPtr<FJsonObject> Bodies;
	const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(ClothCollisionBodies(SkeletalMesh));
	if (FJsonSerializer::Deserialize(Reader, Bodies) && Bodies.IsValid())
	{
		Obj->SetObjectField(TEXT("bodies"), Bodies);
	}
	return ToJson(Obj);
}
