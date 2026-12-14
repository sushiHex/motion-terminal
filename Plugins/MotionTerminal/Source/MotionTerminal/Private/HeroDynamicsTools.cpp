#include "HeroDynamicsTools.h"

#include "ChaosCloth/ChaosClothConfig.h"
#include "ChaosCloth/ChaosClothingSimulationInteractor.h"
#include "ChaosCloth/ChaosClothingSimulation.h"
#include "ChaosCloth/ChaosClothingSimulationCloth.h"
#include "ChaosCloth/ChaosClothingSimulationConfig.h"
#include "ChaosCloth/ChaosClothingSimulationSkeletalMesh.h"   // the asset a running cloth is made from
#include "ChaosCloth/ChaosClothingSimulationSolver.h"
#include "Chaos/CollectionPropertyFacade.h"
#include "Chaos/PBDAnimDriveConstraint.h"
#include "Chaos/PBDAxialSpringConstraints.h"
#include "Chaos/PBDBendingConstraints.h"
#include "Chaos/PBDLongRangeConstraints.h"
#include "Chaos/PBDSpringConstraints.h"
#include "ClothingSimulationInstance.h"
#include "SkeletalMeshTypes.h"                // FScopedSkeletalMeshPostEditChange
#include "BoneWeights.h"                      // UE::AnimationCore::MaxRawBoneWeightFloat: SectionSkin's weight read
#include "Rendering/SkeletalMeshLODModel.h"
#include "Rendering/SkeletalMeshModel.h"
#include "Utils/ClothingMeshUtils.h"
#include "ClothingAsset.h"
#include "ClothingSimulationInteractor.h"
#include "ClothingSystemRuntimeTypes.h"
#include "Rendering/SkeletalMeshLODRenderData.h"
#include "Rendering/SkeletalMeshRenderData.h"
#include "Components/SkeletalMeshComponent.h"
#include "Engine/SkeletalMesh.h"
#include "HeroToolJson.h"
#include "Materials/MaterialInterface.h"
#include "PhysicsEngine/PhysicsAsset.h"
#include "PointWeightMap.h"
#include "Rendering/RenderCommandPipes.h"
#include "RenderingThread.h"
#include "Rendering/ColorVertexBuffer.h"
#include "Animation/MorphTarget.h"                    // FMorphTargetLODModel, FMorphTargetDelta
#include "Components/ExternalMorphSet.h"              // FExternalMorphSet: SetVertexOffsets
#include "RHIShaderPlatform.h"                        // GMaxRHIShaderPlatform
#include "RenderResource.h"                           // BeginInitResource
#include "Materials/Material.h"                       // UMaterial::GetUsageByFlag(MATUSAGE_MorphTargets)
#include "HAL/IConsoleManager.h"                      // r.SkinCache.Mode, reported

#include UE_INLINE_GENERATED_CPP_BY_NAME(HeroDynamicsTools)

using HeroToolJson::Fail;
using HeroToolJson::ToJson;

namespace
{
	/** Each heat-shown mesh's last frame of per-vertex offsets from the animation (ApplyDisplacementHeat's motion). */
	TMap<TWeakObjectPtr<USkeletalMeshComponent>, TArray<FVector3f>> HeatLastOffsets;

	/** The LOD 0 render vertices' final component-space positions, as the GPU skin cache computes them: bone skinning
	    from the component's current bone matrices (ComputeSkinnedPositions: the Dynamics rig's and the reaction's bones
	    included), then each cloth section's vertices rebuilt from the Chaos simulation through the section's mapping and
	    blended in by the cloth weight (GpuSkinCacheComputeShader.usf:258-357). The render path is untouched (CPU
	    skinning crashed Lumen's card capture: docs/specs/2026-10-29-hit-reaction-design.md, the heatmap). Morph targets are not applied (the two compared meshes share them).
	    Skinned (optional): the positions before the cloth, this frame; ClothWeights (optional): each vertex's cloth blend
	    (0 where the cloth does not move it). */
	bool FinalPositions(USkeletalMeshComponent* Mesh, TArray<FVector3f>& Out, FString& Why,
	                    TArray<FVector3f>* Skinned = nullptr, TArray<float>* ClothWeights = nullptr)
	{
		const FSkeletalMeshRenderData* RenderData = Mesh->GetSkeletalMeshRenderData();
		const FSkinWeightVertexBuffer* Weights = Mesh->GetSkinWeightBuffer(0);
		if (!RenderData || RenderData->LODRenderData.Num() == 0 || !Weights)
		{
			Why = TEXT("no LOD 0 render data or skin weights");
			return false;
		}
		const FSkeletalMeshLODRenderData& LOD = RenderData->LODRenderData[0];
		TArray<FMatrix44f> RefToLocal;
		Mesh->GetCurrentRefToLocalMatrices(RefToLocal, 0);
		USkinnedMeshComponent::ComputeSkinnedPositions(Mesh, Out, RefToLocal, LOD, *Weights);
		if (Out.Num() == 0)
		{
			Why = TEXT("no skinned positions");
			return false;
		}
		if (Skinned)
		{
			*Skinned = Out;
		}
		if (ClothWeights)
		{
			ClothWeights->Init(0.f, Out.Num());
		}
		if (Mesh->ClothBlendWeight <= 0.f)
		{
			// renders skinned (as the engine's CPU path skips it, SkeletalMeshComponentPhysics.cpp:2696); reading its
			// cloth data would also make the mesh wait on its cloth task every frame (:3728)
			return true;
		}
		const TMap<int32, FClothSimulData>& Cloth = Mesh->GetCurrentClothingData_GameThread();
		const FVector3f Scale = FVector3f(Mesh->GetComponentTransform().GetScale3D().GetAbs());
		for (const FSkelMeshRenderSection& Section : LOD.RenderSections)
		{
			if (!Section.HasClothingData() || Section.ClothMappingDataLODs.Num() == 0)
			{
				continue;
			}
			const FClothSimulData* Sim = Cloth.Find(Section.CorrespondClothAssetIndex);
			if (!Sim || Sim->LODIndex != 0 || Sim->Positions.Num() == 0)
			{
				// a cloth section with no simulation this frame renders skinned (the GPU's bEnabled false), but a
				// simulating mesh that has none is a missed sample, not a rest pose
				if (Mesh->GetClothingSimulationInteractor())
				{
					Why = FString::Printf(TEXT("no cloth simulation data for asset %d this frame"), Section.CorrespondClothAssetIndex);
					return false;
				}
				continue;
			}
			const TArray<FMeshToMeshVertData>& Map = Section.ClothMappingDataLODs[0];
			const int32 NumVerts = (int32)Section.NumVertices;
			if (NumVerts == 0 || Map.Num() % NumVerts != 0)
			{
				Why = TEXT("a cloth mapping that does not divide into its section's vertices");
				return false;
			}
			const int32 K = Map.Num() / NumVerts;
			const FMatrix44f ClothToLocal(Sim->ComponentRelativeTransform.ToMatrixWithScale());
			for (int32 v = 0; v < NumVerts; ++v)
			{
				FVector3f SimPos = FVector3f::ZeroVector;
				float SumWeights = 0.f, ClothWeight = 0.f;
				for (int32 k = 0; k < K; ++k)
				{
					const FMeshToMeshVertData& M = Map[v * K + k];
					if (M.SourceMeshVertIndices[3] >= 0xFFFF)
					{
						continue;
					}
					const int32 I[3] = {M.SourceMeshVertIndices[0], M.SourceMeshVertIndices[1], M.SourceMeshVertIndices[2]};
					if (I[0] >= Sim->Positions.Num() || I[1] >= Sim->Positions.Num() || I[2] >= Sim->Positions.Num())
					{
						Why = TEXT("a cloth mapping index past the simulation's particles");
						return false;
					}
					ClothWeight += Mesh->ClothBlendWeight * (1.f - M.SourceMeshVertIndices[3] / 65535.f);
					const float W = K > 1 ? M.Weight : 1.f;
					SumWeights = K > 1 ? SumWeights + W : 1.f;
					const FVector4f& B = M.PositionBaryCoordsAndDist;
					const float Bary[3] = {B.X, B.Y, 1.f - B.X - B.Y};
					FVector3f P = FVector3f::ZeroVector;
					for (int32 c = 0; c < 3; ++c)
					{
						P += Bary[c] * (Sim->Positions[I[c]] + Sim->Normals[I[c]] * B.W * Scale[c]);
					}
					SimPos += W * P;
				}
				if (K > 1)
				{
					ClothWeight /= K;
				}
				if (SumWeights > 1e-4f)                 // nonzero only once a valid influence was summed
				{
					const FVector3f Local = ClothToLocal.TransformPosition(SimPos / SumWeights);
					FVector3f& Final = Out[Section.BaseVertexIndex + v];
					Final = FMath::Lerp(Final, Local, ClothWeight);
					if (ClothWeights)
					{
						(*ClothWeights)[Section.BaseVertexIndex + v] = ClothWeight;
					}
				}
			}
		}
		return true;
	}

	/** A LOD 0 render vertex's bone weights by skeleton bone name (normalised), through its section's bone map. */
	TMap<FName, float> VertexBones(const USkeletalMeshComponent* Mesh, const FSkelMeshRenderSection& Section,
	                               const FSkinWeightVertexBuffer& Weights, uint32 Vertex)
	{
		const FReferenceSkeleton& Skeleton = Mesh->GetSkinnedAsset()->GetRefSkeleton();
		TMap<FName, float> Out;
		float Sum = 0.f;
		for (uint32 k = 0; k < Weights.GetMaxBoneInfluences(); ++k)
		{
			const float W = Weights.GetBoneWeight(Vertex, k);
			const uint32 Local = Weights.GetBoneIndex(Vertex, k);
			if (W > 0.f && Section.BoneMap.IsValidIndex(Local))
			{
				Out.FindOrAdd(Skeleton.GetBoneName(Section.BoneMap[Local])) += W;
				Sum += W;
			}
		}
		for (TPair<FName, float>& Pair : Out)
		{
			Pair.Value /= Sum;
		}
		return Out;
	}

	FName Dominant(const TMap<FName, float>& Bones)
	{
		FName Best;
		float BestW = -1.f;
		for (const TPair<FName, float>& Pair : Bones)
		{
			if (Pair.Value > BestW)
			{
				Best = Pair.Key;
				BestW = Pair.Value;
			}
		}
		return Best;
	}

	/** Closest point to P on triangle ABC (Ericson, Real-Time Collision Detection 5.1.5). */
	FVector3f ClosestOnTriangle(const FVector3f& P, const FVector3f& A, const FVector3f& B, const FVector3f& C)
	{
		const FVector3f AB = B - A, AC = C - A, AP = P - A;
		const float D1 = AB | AP, D2 = AC | AP;
		if (D1 <= 0.f && D2 <= 0.f) return A;
		const FVector3f BP = P - B;
		const float D3 = AB | BP, D4 = AC | BP;
		if (D3 >= 0.f && D4 <= D3) return B;
		const float VC = D1 * D4 - D3 * D2;
		if (VC <= 0.f && D1 >= 0.f && D3 <= 0.f) return A + AB * (D1 / (D1 - D3));
		const FVector3f CP = P - C;
		const float D5 = AB | CP, D6 = AC | CP;
		if (D6 >= 0.f && D5 <= D6) return C;
		const float VB = D5 * D2 - D1 * D6;
		if (VB <= 0.f && D2 >= 0.f && D6 <= 0.f) return A + AC * (D2 / (D2 - D6));
		const float VA = D3 * D6 - D5 * D4;
		if (VA <= 0.f && (D4 - D3) >= 0.f && (D5 - D6) >= 0.f) return B + (C - B) * ((D4 - D3) / ((D4 - D3) + (D5 - D6)));
		const float Denom = 1.f / (VA + VB + VC);
		return A + AB * (VB * Denom) + AC * (VC * Denom);
	}

	/** Each limb bone a cloth collides with (BodyBones[i], the bone of a collision body) and its leaf children (the twist
	    helpers that carry the same limb's skin), mapped to its limb i; never an excluded bone (a Dynamics chain). A solid
	    limb is the only surface whose back side is an inside: an open shell (a blade, an armour plate) read 12 cm
	    "inside" behind its face (Aurora's weapon). */
	TMap<FName, int32> LimbBones(const FReferenceSkeleton& Skeleton, const TArray<FName>& BodyBones, const TSet<FName>& Excluded)
	{
		TMap<FName, int32> Out;
		for (int32 b = 0; b < Skeleton.GetNum(); ++b)
		{
			const FName Name = Skeleton.GetBoneName(b);
			const int32 Parent = Skeleton.GetParentIndex(b);
			TArray<int32> Children;
			int32 Limb = BodyBones.IndexOfByKey(Name);
			if (Limb == INDEX_NONE && Parent != INDEX_NONE && Skeleton.GetDirectChildBones(b, Children) == 0)
			{
				Limb = BodyBones.IndexOfByKey(Skeleton.GetBoneName(Parent));
			}
			if (Limb != INDEX_NONE && !Excluded.Contains(Name))
			{
				Out.Add(Name, Limb);
			}
		}
		return Out;
	}

	/** Distance from P to segment A-B. */
	float SegmentDistance(const FVector3f& P, const FVector3f& A, const FVector3f& B)
	{
		const FVector3f AB = B - A;
		const float T = FMath::Clamp(((P - A) | AB) / FMath::Max(AB.SizeSquared(), 1e-6f), 0.f, 1.f);
		return FVector3f::Distance(P, A + AB * T);
	}

	/** What never changes of the body a cloth can penetrate, per mesh and limb set (built once: rebuilding it every
	    frame was most of a 245 ms frame): the triangles of the enabled non-cloth sections whose three
	    vertices the limb bones dominate (LimbBones), each with its outward orientation (the reference-pose face against
	    the stored vertex normals, so a mirrored or flipped winding still reads outward), its witness bone and its limb,
	    and each limb's vertices. */
	struct FLimbTopology
	{
		TArray<FIntVector> Tris;
		TArray<int8> Outward;
		TArray<FName> Bone;                                 // the triangle's first vertex's dominant bone (a witness)
		TArray<int32> Limb;
		TArray<TArray<int32>> LimbVerts;
	};

	const FLimbTopology* LimbTopology(const USkeletalMeshComponent* Mesh, const FSkeletalMeshLODRenderData& LOD,
	                                  const FSkinWeightVertexBuffer& Weights, const TArray<FName>& BodyBones,
	                                  const TArray<FName>& ExcludeBones, FString& Why)
	{
		static TMap<FString, FLimbTopology> Cache;
		TArray<FString> Excluded;
		for (const FName& B : ExcludeBones)
		{
			Excluded.Add(B.ToString());
		}
		Excluded.Sort();
		// the LOD render data's address: a reimport or a rebuild of the mesh makes new render data, so a new entry
		FString CacheKey = FString::Printf(TEXT("%s|%p|%u|"), *Mesh->GetSkinnedAsset()->GetPathName(), &LOD, LOD.GetNumVertices());
		for (const FName& B : BodyBones)
		{
			CacheKey += B.ToString() + TEXT(",");
		}
		CacheKey += TEXT("|") + FString::Join(Excluded, TEXT(","));
		if (const FLimbTopology* Hit = Cache.Find(CacheKey))
		{
			return Hit;
		}
		TArray<uint32> Indices;
		LOD.MultiSizeIndexContainer.GetIndexBuffer(Indices);
		if (Indices.Num() == 0)
		{
			Why = TEXT("no CPU index buffer for LOD 0");
			return nullptr;
		}
		const TMap<FName, int32> Limbs = LimbBones(Mesh->GetSkinnedAsset()->GetRefSkeleton(), BodyBones, TSet<FName>(ExcludeBones));
		const FPositionVertexBuffer& Ref = LOD.StaticVertexBuffers.PositionVertexBuffer;
		const FStaticMeshVertexBuffer& Tangents = LOD.StaticVertexBuffers.StaticMeshVertexBuffer;
		FLimbTopology Topo;
		Topo.LimbVerts.SetNum(BodyBones.Num());
		TMap<uint32, FName> DominantOf;
		TArray<TSet<int32>> Seen;          // per limb: a vertex two limbs share belongs to both (its radius)
		Seen.SetNum(BodyBones.Num());
		for (const FSkelMeshRenderSection& Section : LOD.RenderSections)
		{
			if (Section.HasClothingData() || Section.bDisabled)
			{
				continue;
			}
			for (uint32 t = 0; t < Section.NumTriangles; ++t)
			{
				const uint32 Base = Section.BaseIndex + 3 * t;
				if (Base + 2 >= (uint32)Indices.Num())
				{
					break;
				}
				const FIntVector T(Indices[Base], Indices[Base + 1], Indices[Base + 2]);
				bool bKeep = true;
				for (int32 c = 0; c < 3 && bKeep; ++c)
				{
					if ((uint32)T[c] >= LOD.GetNumVertices())
					{
						Why = TEXT("an index past the render vertices");
						return nullptr;
					}
					FName* Known = DominantOf.Find(T[c]);
					const FName B = Known ? *Known : DominantOf.Add(T[c], Dominant(VertexBones(Mesh, Section, Weights, T[c])));
					bKeep = Limbs.Contains(B);
				}
				if (!bKeep)
				{
					continue;
				}
				const FVector3f FaceRef = (Ref.VertexPosition(T[1]) - Ref.VertexPosition(T[0]))
					^ (Ref.VertexPosition(T[2]) - Ref.VertexPosition(T[0]));
				const FVector4f N = Tangents.VertexTangentZ(T[0]) + Tangents.VertexTangentZ(T[1]) + Tangents.VertexTangentZ(T[2]);
				const int32 L = Limbs[DominantOf[T[0]]];
				Topo.Tris.Add(T);
				Topo.Outward.Add((FaceRef | FVector3f(N.X, N.Y, N.Z)) >= 0.f ? 1 : -1);
				Topo.Bone.Add(DominantOf[T[0]]);
				Topo.Limb.Add(L);
				for (int32 c = 0; c < 3; ++c)
				{
					if (!Seen[L].Contains(T[c]))
					{
						Seen[L].Add(T[c]);
						Topo.LimbVerts[L].Add(T[c]);
					}
				}
			}
		}
		if (Topo.Tris.Num() == 0)
		{
			Why = TEXT("no body triangles: no enabled non-cloth triangle is all on the limb bones");
			return nullptr;
		}
		return &Cache.Add(CacheKey, MoveTemp(Topo));
	}

	/** The body a cloth can penetrate, this frame: the limb topology at the frame's positions, each limb's axis (its
	    collision body's bone to its aim) and its radius about it (its farthest vertex), the triangles hashed into a
	    uniform grid. */
	struct FBodySurface
	{
		static constexpr float Cell = 3.f;
		const FLimbTopology* Topo = nullptr;
		TArray<TPair<FVector3f, FVector3f>> Axes;           // per limb: its bone and its aim, component space
		TArray<float> Radius;                               // per limb: its farthest vertex from its axis
		TMap<FIntVector, TArray<int32>> Grid;
		const TArray<FVector3f>* Pos = nullptr;

		static FIntVector Key(const FVector3f& P)
		{
			return FIntVector(FMath::FloorToInt(P.X / Cell), FMath::FloorToInt(P.Y / Cell), FMath::FloorToInt(P.Z / Cell));
		}

		void Build(const FLimbTopology& InTopo, const TArray<FVector3f>& Frame)
		{
			Topo = &InTopo;
			Pos = &Frame;
			Radius.Init(0.f, Axes.Num());
			for (int32 L = 0; L < Axes.Num(); ++L)
			{
				for (int32 V : Topo->LimbVerts[L])
				{
					Radius[L] = FMath::Max(Radius[L], SegmentDistance(Frame[V], Axes[L].Key, Axes[L].Value));
				}
			}
			for (int32 i = 0; i < Topo->Tris.Num(); ++i)
			{
				const FIntVector& T = Topo->Tris[i];
				FBox3f Box(ForceInit);
				for (int32 c = 0; c < 3; ++c)
				{
					Box += Frame[T[c]];
				}
				const FIntVector Lo = Key(Box.Min), Hi = Key(Box.Max);
				for (int32 x = Lo.X; x <= Hi.X; ++x)
					for (int32 y = Lo.Y; y <= Hi.Y; ++y)
						for (int32 z = Lo.Z; z <= Hi.Z; ++z)
							Grid.FindOrAdd(FIntVector(x, y, z)).Add(i);
			}
		}

		/** How deep P is behind the closest body triangle (negative: in front), or false when P is clear of every
		    limb: farther from each limb's axis than its radius. An inside needs d(P, axis) < d(Q, axis) <= Radius, so a
		    point outside every limb's capsule cannot be one and is not searched. The search reaches 2 x Radius + the
		    axis's length (two points within Radius of one segment are no farther apart): the radius alone does not bound
		    |P - Q| (a point inside could sit farther than the radius from its closest face). */
		bool Depth(const FVector3f& P, float& OutDepth, int32& OutTri, FVector3f& OutClosest) const
		{
			float SearchCm = 0.f;
			for (int32 L = 0; L < Axes.Num(); ++L)
			{
				if (SegmentDistance(P, Axes[L].Key, Axes[L].Value) <= Radius[L])
				{
					SearchCm = FMath::Max(SearchCm, 2.f * Radius[L] + FVector3f::Distance(Axes[L].Key, Axes[L].Value));
				}
			}
			if (SearchCm <= 0.f)
			{
				return false;
			}
			const TArray<FIntVector>& Tris = Topo->Tris;
			const FIntVector C = Key(P);
			const int32 Rings = FMath::CeilToInt(SearchCm / Cell) + 1;
			float Best = TNumericLimits<float>::Max();
			OutTri = INDEX_NONE;
			for (int32 r = 1; r <= Rings; ++r)
			{
				for (int32 x = -r; x <= r; ++x)
					for (int32 y = -r; y <= r; ++y)
						for (int32 z = -r; z <= r; ++z)
						{
							if (FMath::Max3(FMath::Abs(x), FMath::Abs(y), FMath::Abs(z)) != r && r > 1)
							{
								continue;                   // only the new shell: the inner cells were searched
							}
							const TArray<int32>* Bucket = Grid.Find(C + FIntVector(x, y, z));
							if (!Bucket)
							{
								continue;
							}
							for (int32 i : *Bucket)
							{
								const FIntVector& T = Tris[i];
								const FVector3f Q = ClosestOnTriangle(P, (*Pos)[T.X], (*Pos)[T.Y], (*Pos)[T.Z]);
								const float D = FVector3f::DistSquared(P, Q);
								if (D < Best)
								{
									Best = D;
									OutTri = i;
									OutClosest = Q;
								}
							}
						}
				// every triangle closer than (r - 1) cells has been seen once the shell r is done
				if (OutTri != INDEX_NONE && FMath::Sqrt(Best) <= (r - 1) * Cell)
				{
					break;
				}
			}
			if (OutTri == INDEX_NONE || FMath::Sqrt(Best) > SearchCm)
			{
				return false;
			}
			const FIntVector& T = Tris[OutTri];
			const FVector3f Normal = (((*Pos)[T.Y] - (*Pos)[T.X]) ^ ((*Pos)[T.Z] - (*Pos)[T.X])) * Topo->Outward[OutTri];
			const float Dist = FMath::Sqrt(Best);
			// Inside: behind the face AND nearer the limb's axis than the surface point it was matched to (a limb
			// surrounds its bone). Past a skin section's open end (where a boot or an armour plate begins) the closest
			// feature is an edge whose facing says nothing: a point 20 cm out read 20 cm "inside" a calf.
			const TPair<FVector3f, FVector3f>& Axis = Axes[Topo->Limb[OutTri]];
			const bool bInside = ((P - OutClosest) | Normal) < 0.f
				&& SegmentDistance(P, Axis.Key, Axis.Value) < SegmentDistance(OutClosest, Axis.Key, Axis.Value);
			OutDepth = bInside ? Dist : -Dist;
			return true;
		}
	};
}

FString UHeroDynamicsTools::SetClothCollision(USkeletalMeshComponent* Mesh, bool bContinuous, int32 Substeps)
{
	if (!Mesh || !Mesh->GetSkeletalMeshAsset())
	{
		return Fail(TEXT("no skeletal mesh"));
	}
	UClothingSimulationInteractor* Sim = Mesh->GetClothingSimulationInteractor();
	if (!Sim)
	{
		return Fail(TEXT("the mesh has no clothing simulation interactor (no clothing, or not simulating yet)"));
	}
	const TSharedRef<FJsonObject> Assets = MakeShared<FJsonObject>();
	for (UClothingAssetBase* Base : Mesh->GetSkeletalMeshAsset()->GetMeshClothingAssets())
	{
		const UClothingAssetCommon* Asset = Cast<UClothingAssetCommon>(Base);
		if (!Asset)
		{
			continue;
		}
		const UChaosClothConfig* Config = nullptr;
		for (const TPair<FName, TObjectPtr<UClothConfigBase>>& Pair : Asset->ClothConfigs)
		{
			Config = Config ? Config : Cast<UChaosClothConfig>(Pair.Value.Get());
		}
		UChaosClothingInteractor* Cloth = Cast<UChaosClothingInteractor>(Sim->GetClothingInteractor(Asset->GetFName()));
		if (!Config || !Cloth)
		{
			return Fail(FString::Printf(TEXT("clothing asset %s has no Chaos config or no interactor"), *Asset->GetName()));
		}
		Cloth->SetCollision(Config->CollisionThickness, Config->FrictionCoefficient, bContinuous, Config->SelfCollisionThickness);
		const TSharedRef<FJsonObject> Entry = MakeShared<FJsonObject>();
		Entry->SetNumberField(TEXT("thickness"), Config->CollisionThickness);
		Entry->SetNumberField(TEXT("friction"), Config->FrictionCoefficient);
		Entry->SetNumberField(TEXT("self_thickness"), Config->SelfCollisionThickness);
		Entry->SetBoolField(TEXT("ccd"), bContinuous);
		for (const TPair<FName, TObjectPtr<UClothConfigBase>>& Pair : Asset->ClothConfigs)   // the shared one among them
		{
			if (const UChaosClothSharedSimConfig* Shared = Cast<UChaosClothSharedSimConfig>(Pair.Value.Get()))
			{
				Entry->SetNumberField(TEXT("asset_substeps"), Shared->SubdivisionCount);
				Entry->SetNumberField(TEXT("asset_iterations"), Shared->IterationCount);
			}
		}
		Assets->SetObjectField(Asset->GetName(), Entry);
	}
	if (Assets->Values.Num() == 0)
	{
		return Fail(TEXT("the mesh has no Chaos clothing assets"));
	}
	if (Substeps > 0)
	{
		Sim->SetNumSubsteps(Substeps);                      // the whole solver: every asset on the mesh
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetNumberField(TEXT("substeps"), Substeps);
	Obj->SetObjectField(TEXT("assets"), Assets);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::BeginDisplacementHeat(USkeletalMeshComponent* Shown, USkeletalMeshComponent* Reference,
                                                  UMaterialInterface* HeatMaterial)
{
	if (!Shown || !Reference || !HeatMaterial)
	{
		return Fail(TEXT("needs two meshes and a heat material"));
	}
	if (Shown->GetSkeletalMeshAsset() != Reference->GetSkeletalMeshAsset())
	{
		return Fail(TEXT("the two meshes use different skeletal mesh assets: their vertices do not correspond"));
	}
	if (Reference->ClothBlendWeight > 0.f && Reference->GetClothingSimulationInteractor())
	{
		return Fail(TEXT("the reference mesh's cloth is not blended out (ClothBlendWeight > 0): it is not the animation"));
	}
	for (USkeletalMeshComponent* Mesh : {Shown, Reference})
	{
		Mesh->SetForcedLOD(1);                              // 1-based: LOD 0, so both have the same render vertices
	}
	// Only the shown mesh's cloth is read (the reference's is blended out): the wait serialises its cloth task with
	// the game thread so the data is this frame's.
	Shown->bWaitForParallelClothTask = true;
	// over the mesh's own materials: the overlay pass reuses each section's vertex factory, so it reads the same vertex
	// colours (SkeletalMeshSceneProxy.cpp:839)
	Shown->SetOverlayMaterial(HeatMaterial);
	// The heat's vertex colour buffer, made ONCE here (it flushes and rebuilds the render state,
	// SkinnedMeshComponent.cpp:5290-5292); each frame then rewrites its contents in place (ApplyDisplacementHeat).
	const FSkeletalMeshRenderData* RenderData = Shown->GetSkeletalMeshRenderData();
	if (!RenderData || RenderData->LODRenderData.Num() == 0)
	{
		return Fail(TEXT("no LOD 0 render data"));
	}
	TArray<FColor> Zeros;
	Zeros.Init(FColor(0, 0, 0, 255), RenderData->LODRenderData[0].StaticVertexBuffers.PositionVertexBuffer.GetNumVertices());
	Shown->SetVertexColorOverride(0, Zeros);
	HeatLastOffsets.Remove(Shown);                      // a new take's motion starts from its own first frame
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetNumberField(TEXT("vertices"), Zeros.Num());
	return ToJson(Obj);
}

FString UHeroDynamicsTools::ApplyDisplacementHeat(USkeletalMeshComponent* Shown, USkeletalMeshComponent* Reference,
                                                  float ScaleCm)
{
	if (!Shown || !Reference || ScaleCm <= 0.f)
	{
		return Fail(TEXT("needs two meshes and a positive scale"));
	}
	TArray<FVector3f> A, B;
	TArray<float> ClothWeights;
	FString Why;
	// a frame that cannot be measured is NOT neutral heat: it is no measurement
	if (!FinalPositions(Shown, A, Why, nullptr, &ClothWeights) || !FinalPositions(Reference, B, Why))
	{
		return Fail(Why);
	}
	if (A.Num() != B.Num())
	{
		return Fail(FString::Printf(TEXT("the meshes' vertices do not correspond (%d / %d)"), A.Num(), B.Num()));
	}
	// Re-read every frame, never cached: InitLODInfos and ClearVertexColorOverride free it.
	FColorVertexBuffer* Buffer = Shown->LODInfo.IsValidIndex(0) ? Shown->LODInfo[0].OverrideVertexColors : nullptr;
	if (!Buffer || (int32)Buffer->GetNumVertices() != A.Num())
	{
		return Fail(TEXT("the heat colour buffer is missing or does not match the mesh (BeginDisplacementHeat makes it)"));
	}
	TArray<FColor> Colors;
	Colors.SetNumUninitialized(A.Num());
	float Max = 0.f;
	// The cloth's motion relative to the animation: per cloth-moved vertex, how far its offset from the animation moved
	// since the last frame, as an RMS (a sum of squares: panels swinging opposite ways never
	// cancel). The last frame's offsets are kept per shown mesh; BeginDisplacementHeat clears them.
	TArray<FVector3f>& Last = HeatLastOffsets.FindOrAdd(Shown);
	const bool bHasLast = Last.Num() == A.Num();
	Last.SetNum(A.Num());
	// The ripple: that motion less the cloth's common motion this frame (its mean), what is left when the garment
	// moves as one sheet (a damping that kept the swing and lost the folds looked "floaty and rigid").
	double MotionSq = 0.0, OffsetSq = 0.0;
	FVector3d MotionSum = FVector3d::ZeroVector;
	int32 ClothCount = 0;
	for (int32 i = 0; i < A.Num(); ++i)
	{
		const float D = FVector3f::Distance(A[i], B[i]);
		Colors[i] = FColor((uint8)FMath::RoundToInt(255.f * FMath::Clamp(D / ScaleCm, 0.f, 1.f)), 0, 0, 255);
		Max = FMath::Max(Max, D);
		const FVector3f Offset = A[i] - B[i];
		if (ClothWeights.IsValidIndex(i) && ClothWeights[i] > 0.f)
		{
			if (bHasLast)
			{
				const FVector3f Step = Offset - Last[i];
				MotionSq += Step.SizeSquared();
				MotionSum += FVector3d(Step);
			}
			OffsetSq += Offset.SizeSquared();
			++ClothCount;
		}
		Last[i] = Offset;
	}
	// sum |s - m|^2 = sum |s|^2 - n |m|^2 (m the mean step)
	const double RippleSq = ClothCount > 0
		? FMath::Max(0.0, MotionSq - MotionSum.SizeSquared() / ClothCount) : 0.0;
	// Rewritten in place on the render thread, on the pipe the buffer was made on: the same resource, so the vertex
	// factory and skin cache keep it, with no flush and no render state rebuild.
	ENQUEUE_RENDER_COMMAND(MotionTerminalHeatUpload)(UE::RenderCommandPipe::SkeletalMesh,
		[Buffer, Packed = MoveTemp(Colors)](FRHICommandList& RHICmdList)
		{
			if (!Buffer->VertexBufferRHI)
			{
				return;
			}
			const uint32 Bytes = Packed.Num() * sizeof(FColor);
			void* Dest = RHICmdList.LockBuffer(Buffer->VertexBufferRHI, 0, Bytes, RLM_WriteOnly);
			FMemory::Memcpy(Dest, Packed.GetData(), Bytes);
			RHICmdList.UnlockBuffer(Buffer->VertexBufferRHI);
		});
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetNumberField(TEXT("vertices"), A.Num());
	Obj->SetNumberField(TEXT("max_cm"), Max);
	Obj->SetNumberField(TEXT("cloth_vertices"), ClothCount);
	if (ClothCount > 0)
	{
		Obj->SetNumberField(TEXT("cloth_rms_cm"), FMath::Sqrt(OffsetSq / ClothCount));
		if (bHasLast)
		{
			Obj->SetNumberField(TEXT("cloth_motion_cm"), FMath::Sqrt(MotionSq / ClothCount));
			Obj->SetNumberField(TEXT("cloth_ripple_cm"), FMath::Sqrt(RippleSq / ClothCount));
		}
	}
	return ToJson(Obj);
}

void HeroDynamics::ClothReach(TConstArrayView<FMeshToMeshVertData> Map, int32 NumVerts, const FPointWeightMap* MaxDist,
                              float Scale, TArray<float>& OutReach)
{
	if (NumVerts <= 0 || Map.Num() % NumVerts != 0)
	{
		OutReach.Init(FLT_MAX, FMath::Max(NumVerts, 0));
		return;
	}
	OutReach.Init(0.f, NumVerts);
	const int32 K = Map.Num() / NumVerts;
	for (int32 v = 0; v < NumVerts; ++v)
	{
		for (int32 k = 0; k < K; ++k)
		{
			const FMeshToMeshVertData& M = Map[v * K + k];
			if (M.SourceMeshVertIndices[3] >= 0xFFFF)
			{
				continue;                       // no simulation for this influence: the same test FinalPositions makes
			}
			if (!MaxDist)
			{
				OutReach[v] = FLT_MAX;
				continue;
			}
			for (int32 c = 0; c < 3; ++c)
			{
				const int32 Particle = M.SourceMeshVertIndices[c];
				if (MaxDist->Values.IsValidIndex(Particle))
				{
					// Chaos makes a particle kinematic on its painted value alone, before the component's scale
					// applies (ChaosClothingSimulationCloth.cpp:296-300, ChaosClothingSimulation.cpp:627)
					const float Painted = MaxDist->Values[Particle];
					OutReach[v] = FMath::Max(OutReach[v], Painted < HeroDynamics::PinnedReachCm ? 0.f : Painted * Scale);
				}
			}
		}
	}
}

namespace
{
	/** One cloth section's per-vertex reach (HeroDynamics::ClothReach, from its clothing asset's painted max distance and
	    the component's max-distance scale) and the asset's name. Built once per mesh, section and scale, as LimbTopology
	    is: the painted map does not change while the editor runs the drive. */
	struct FSectionReach
	{
		FString Asset;
		TArray<float> Reach;
	};

	/** The returned reference is valid until the next call (a later entry can move the cache). */
	const FSectionReach& SectionReach(USkeletalMeshComponent* Mesh, const FSkeletalMeshLODRenderData& LOD, int32 SectionIndex)
	{
		static TMap<FString, FSectionReach> Cache;
		const float Scale = Mesh->GetClothMaxDistanceScale();
		// the LOD render data's address, as LimbTopology keys it: a rebuilt mesh makes new render data, so a new entry
		const FString Key = FString::Printf(TEXT("%s|%p|%u|%d|%.6f"), *Mesh->GetSkinnedAsset()->GetPathName(), &LOD,
		                                    LOD.GetNumVertices(), SectionIndex, Scale);
		if (const FSectionReach* Hit = Cache.Find(Key))
		{
			return *Hit;
		}
		const FSkelMeshRenderSection& Section = LOD.RenderSections[SectionIndex];
		FSectionReach Out;
		const FPointWeightMap* MaxDistance = nullptr;
		if (USkeletalMesh* SkeletalMesh = Cast<USkeletalMesh>(Mesh->GetSkinnedAsset()))
		{
			// the same read GarmentPoints makes of what Chaos simulates, through the section's own asset and LOD
			if (const UClothingAssetCommon* Asset = Cast<UClothingAssetCommon>(SkeletalMesh->GetSectionClothingAsset(0, SectionIndex)))
			{
				Out.Asset = Asset->GetName();
				if (Asset->LodData.IsValidIndex(Section.ClothingData.AssetLodIndex))
				{
					MaxDistance = Asset->LodData[Section.ClothingData.AssetLodIndex].PhysicalMeshData
						.FindWeightMap(EWeightMapTargetCommon::MaxDistance);
				}
			}
		}
		HeroDynamics::ClothReach(Section.ClothMappingDataLODs[0], (int32)Section.NumVertices, MaxDistance, Scale, Out.Reach);
		return Cache.Add(Key, MoveTemp(Out));
	}
}

FString UHeroDynamicsTools::MeasureClothPenetration(USkeletalMeshComponent* Mesh, const TArray<FName>& BodyBones,
                                                    const TArray<FName>& Aims, const TArray<FName>& ExcludeBones,
                                                    float TolCm)
{
	if (!Mesh || !Mesh->GetSkinnedAsset() || TolCm < 0.f)
	{
		return Fail(TEXT("needs a skeletal mesh and a tolerance >= 0"));
	}
	TArray<FVector3f> Final, Skinned;
	TArray<float> Cloth;
	FString Why;
	if (!FinalPositions(Mesh, Final, Why, &Skinned, &Cloth))
	{
		return Fail(Why);
	}
	const FSkeletalMeshLODRenderData& LOD = Mesh->GetSkeletalMeshRenderData()->LODRenderData[0];
	FBodySurface Body;
	const FReferenceSkeleton& Skeleton = Mesh->GetSkinnedAsset()->GetRefSkeleton();
	if (BodyBones.Num() != Aims.Num())
	{
		return Fail(TEXT("one aim per body bone"));
	}
	for (int32 i = 0; i < BodyBones.Num(); ++i)
	{
		const int32 A = Skeleton.FindBoneIndex(BodyBones[i]), B = Skeleton.FindBoneIndex(Aims[i]);
		if (A == INDEX_NONE || B == INDEX_NONE || !Mesh->GetComponentSpaceTransforms().IsValidIndex(FMath::Max(A, B)))
		{
			return Fail(FString::Printf(TEXT("limb %s -> %s is not on the skeleton"), *BodyBones[i].ToString(), *Aims[i].ToString()));
		}
		Body.Axes.Emplace(FVector3f(Mesh->GetComponentSpaceTransforms()[A].GetLocation()),
		                  FVector3f(Mesh->GetComponentSpaceTransforms()[B].GetLocation()));
	}
	const FLimbTopology* Topo = LimbTopology(Mesh, LOD, *Mesh->GetSkinWeightBuffer(0), BodyBones, ExcludeBones, Why);
	if (!Topo)
	{
		return Fail(Why);
	}
	Body.Build(*Topo, Final);
	// Per simulated vertex: how deep the cloth is inside the body, less how deep the same vertex already was, skinned
	// before the cloth, against the same body this frame (an overlap the art already has at that vertex is its
	// allowance, and only its own: one overlap never pays for another).
	// Tallied per cloth section, since one pooled maximum hid which garment it came from; a vertex the simulation cannot
	// move (reach under the kinematic threshold) is the skin, and is counted as pinned, never tested.
	struct FTally
	{
		int32 Section = INDEX_NONE;
		FString Asset;
		int32 Tested = 0, Pinned = 0, Clear = 0, Over = 0, Worst = INDEX_NONE, WorstTri = INDEX_NONE;
		float MaxAdded = 0.f, MaxRaw = 0.f, WorstRaw = 0.f, WorstBase = 0.f, WorstReach = 0.f;
		FVector3f WorstClosest = FVector3f::ZeroVector;
		// the deepest vertex as seen (raw, no allowance for the art's own overlap) and how many are past the tolerance
		int32 OverRaw = 0, RawWorst = INDEX_NONE, RawWorstTri = INDEX_NONE;
		float RawWorstBase = 0.f, RawWorstReach = 0.f;
		FVector3f RawWorstClosest = FVector3f::ZeroVector;
		// the held vertices (pinned, or drawn from their own skin): never tested above, but how deep they sit in the
		// body as drawn is what says whether a garment's attach line is inside a limb (reported, gated nowhere)
		int32 Held = 0, HeldInside = 0, HeldOver = 0, HeldWorst = INDEX_NONE, HeldWorstTri = INDEX_NONE;
		float HeldMaxRaw = 0.f;
		FVector3f HeldWorstClosest = FVector3f::ZeroVector;
		void Hold(const FBodySurface& Body, const TArray<FVector3f>& Final, int32 v, float Tol)
		{
			++Held;
			float Raw;
			int32 Tri;
			FVector3f Closest;
			if (!Body.Depth(Final[v], Raw, Tri, Closest) || Raw <= 0.f)
			{
				return;
			}
			++HeldInside;
			HeldOver += Raw > Tol ? 1 : 0;
			if (Raw > HeldMaxRaw)
			{
				HeldMaxRaw = Raw;
				HeldWorst = v;
				HeldWorstTri = Tri;
				HeldWorstClosest = Closest;
			}
		}
	};
	TArray<FTally> Tallies;
	for (int32 s = 0; s < LOD.RenderSections.Num(); ++s)
	{
		const FSkelMeshRenderSection& Section = LOD.RenderSections[s];
		if (!Section.HasClothingData() || Section.ClothMappingDataLODs.Num() == 0)
		{
			continue;
		}
		const FSectionReach& Reach = SectionReach(Mesh, LOD, s);
		FTally& T = Tallies.AddDefaulted_GetRef();
		T.Section = s;
		T.Asset = Reach.Asset;
		for (int32 i = 0; i < (int32)Section.NumVertices; ++i)
		{
			const int32 v = Section.BaseVertexIndex + i;
			if (!Final.IsValidIndex(v))
			{
				continue;
			}
			if (Cloth[v] <= 0.f)
			{
				T.Hold(Body, Final, v, TolCm);
				continue;
			}
			if (Reach.Reach.IsValidIndex(i) && Reach.Reach[i] < HeroDynamics::PinnedReachCm)
			{
				++T.Pinned;
				T.Hold(Body, Final, v, TolCm);
				continue;
			}
			++T.Tested;
			float Raw, Base;
			int32 Tri, BaseTri;
			FVector3f Closest, BaseClosest;
			if (!Body.Depth(Final[v], Raw, Tri, Closest) || Raw <= 0.f)
			{
				++T.Clear;                  // outside every limb's reach, or in front of the closest surface
				continue;
			}
			// the allowance only for a vertex that is inside: the same vertex skinned before the cloth, same body
			const float Allowed = Body.Depth(Skinned[v], Base, BaseTri, BaseClosest) ? FMath::Max(0.f, Base) : 0.f;
			const float Added = FMath::Max(0.f, Raw - Allowed);
			T.Over += Added > TolCm ? 1 : 0;
			T.OverRaw += Raw > TolCm ? 1 : 0;
			if (Raw > T.MaxRaw)
			{
				T.MaxRaw = Raw;
				T.RawWorst = v;
				T.RawWorstTri = Tri;
				T.RawWorstBase = Allowed;
				T.RawWorstReach = Reach.Reach.IsValidIndex(i) ? Reach.Reach[i] : 0.f;
				T.RawWorstClosest = Closest;
			}
			if (Added > T.MaxAdded)
			{
				T.MaxAdded = Added;
				T.Worst = v;
				T.WorstTri = Tri;
				T.WorstRaw = Raw;
				T.WorstBase = Allowed;
				T.WorstReach = Reach.Reach.IsValidIndex(i) ? Reach.Reach[i] : 0.f;
				T.WorstClosest = Closest;
			}
		}
	}
	auto Vec = [](const FVector3f& P) {
		return TArray<TSharedPtr<FJsonValue>>{MakeShared<FJsonValueNumber>(P.X), MakeShared<FJsonValueNumber>(P.Y),
		                                      MakeShared<FJsonValueNumber>(P.Z)};
	};
	auto WorstJson = [&](const FTally& T) {
		const TSharedRef<FJsonObject> W = MakeShared<FJsonObject>();
		W->SetNumberField(TEXT("vertex"), T.Worst);
		W->SetNumberField(TEXT("section"), T.Section);
		W->SetStringField(TEXT("asset"), T.Asset);
		W->SetStringField(TEXT("body_bone"), Topo->Bone[T.WorstTri].ToString());
		W->SetNumberField(TEXT("raw_cm"), T.WorstRaw);
		W->SetNumberField(TEXT("allowed_cm"), T.WorstBase);
		W->SetNumberField(TEXT("reach_cm"), T.WorstReach);
		W->SetNumberField(TEXT("moved_cm"), FVector3f::Distance(Final[T.Worst], Skinned[T.Worst]));
		W->SetNumberField(TEXT("cloth_weight"), Cloth[T.Worst]);
		W->SetArrayField(TEXT("point"), Vec(Final[T.Worst]));
		W->SetArrayField(TEXT("closest"), Vec(T.WorstClosest));
		return W;
	};
	auto WorstRawJson = [&](const FTally& T) {           // the deepest as seen, whatever the art's own overlap
		const TSharedRef<FJsonObject> W = MakeShared<FJsonObject>();
		W->SetNumberField(TEXT("vertex"), T.RawWorst);
		W->SetNumberField(TEXT("section"), T.Section);
		W->SetStringField(TEXT("asset"), T.Asset);
		W->SetStringField(TEXT("body_bone"), Topo->Bone[T.RawWorstTri].ToString());
		W->SetNumberField(TEXT("raw_cm"), T.MaxRaw);
		W->SetNumberField(TEXT("allowed_cm"), T.RawWorstBase);
		W->SetNumberField(TEXT("reach_cm"), T.RawWorstReach);
		W->SetNumberField(TEXT("moved_cm"), FVector3f::Distance(Final[T.RawWorst], Skinned[T.RawWorst]));
		W->SetArrayField(TEXT("point"), Vec(Final[T.RawWorst]));
		W->SetArrayField(TEXT("closest"), Vec(T.RawWorstClosest));
		return W;
	};
	// the top level: counts summed over the sections, depths the maximum, the worst record the deepest section's
	int32 Tested = 0, Pinned = 0, Clear = 0, Over = 0, OverRaw = 0;
	float MaxAdded = 0.f, MaxRaw = 0.f;
	const FTally* WorstTally = nullptr;
	const FTally* RawTally = nullptr;
	TArray<TSharedPtr<FJsonValue>> Sections;
	for (const FTally& T : Tallies)
	{
		Tested += T.Tested;
		Pinned += T.Pinned;
		Clear += T.Clear;
		Over += T.Over;
		OverRaw += T.OverRaw;
		MaxAdded = FMath::Max(MaxAdded, T.MaxAdded);
		MaxRaw = FMath::Max(MaxRaw, T.MaxRaw);
		if (T.Worst != INDEX_NONE && (!WorstTally || T.MaxAdded > WorstTally->MaxAdded))
		{
			WorstTally = &T;
		}
		if (T.RawWorst != INDEX_NONE && (!RawTally || T.MaxRaw > RawTally->MaxRaw))
		{
			RawTally = &T;
		}
		const TSharedRef<FJsonObject> S = MakeShared<FJsonObject>();
		S->SetNumberField(TEXT("section"), T.Section);
		S->SetStringField(TEXT("asset"), T.Asset);
		S->SetNumberField(TEXT("tested"), T.Tested);
		S->SetNumberField(TEXT("pinned"), T.Pinned);
		S->SetNumberField(TEXT("clear"), T.Clear);
		S->SetNumberField(TEXT("over_tol"), T.Over);
		S->SetNumberField(TEXT("max_cm"), T.MaxAdded);
		S->SetNumberField(TEXT("max_raw_cm"), T.MaxRaw);
		S->SetNumberField(TEXT("over_tol_raw"), T.OverRaw);
		if (T.Worst != INDEX_NONE)
		{
			S->SetObjectField(TEXT("worst"), WorstJson(T));
		}
		if (T.RawWorst != INDEX_NONE)
		{
			S->SetObjectField(TEXT("worst_raw"), WorstRawJson(T));
		}
		S->SetNumberField(TEXT("held"), T.Held);
		S->SetNumberField(TEXT("held_inside"), T.HeldInside);
		S->SetNumberField(TEXT("held_over_tol"), T.HeldOver);
		S->SetNumberField(TEXT("held_max_raw_cm"), T.HeldMaxRaw);
		if (T.HeldWorst != INDEX_NONE)
		{
			const TSharedRef<FJsonObject> W = MakeShared<FJsonObject>();
			W->SetNumberField(TEXT("vertex"), T.HeldWorst);
			W->SetStringField(TEXT("body_bone"), Topo->Bone[T.HeldWorstTri].ToString());
			W->SetNumberField(TEXT("raw_cm"), T.HeldMaxRaw);
			W->SetArrayField(TEXT("point"), Vec(Final[T.HeldWorst]));
			W->SetArrayField(TEXT("closest"), Vec(T.HeldWorstClosest));
			S->SetObjectField(TEXT("held_worst"), W);
		}
		Sections.Add(MakeShared<FJsonValueObject>(S));
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetNumberField(TEXT("tested"), Tested);
	Obj->SetNumberField(TEXT("pinned"), Pinned);
	Obj->SetNumberField(TEXT("clear"), Clear);
	Obj->SetNumberField(TEXT("body_triangles"), Topo->Tris.Num());
	TArray<TSharedPtr<FJsonValue>> Radii;                 // each limb's radius this frame: what the admission reads
	for (float R : Body.Radius)
	{
		Radii.Add(MakeShared<FJsonValueNumber>(R));
	}
	Obj->SetArrayField(TEXT("limb_radius_cm"), Radii);
	Obj->SetNumberField(TEXT("over_tol"), Over);
	Obj->SetNumberField(TEXT("max_cm"), MaxAdded);
	Obj->SetNumberField(TEXT("max_raw_cm"), MaxRaw);
	Obj->SetNumberField(TEXT("over_tol_raw"), OverRaw);
	if (WorstTally)
	{
		Obj->SetObjectField(TEXT("worst"), WorstJson(*WorstTally));
	}
	if (RawTally)
	{
		Obj->SetObjectField(TEXT("worst_raw"), WorstRawJson(*RawTally));
	}
	Obj->SetArrayField(TEXT("sections"), Sections);
	return ToJson(Obj);
}

namespace
{
	/** Reference-pose component-space positions of the LOD 0 render vertices of the enabled sections that are not cloth,
	    among them those Keep(Section, vertex) accepts, as a flat [x0, y0, z0, x1, ...] (mm-rounded). */
	template <typename FKeep>
	TArray<TSharedPtr<FJsonValue>> SectionPoints(const FSkeletalMeshLODRenderData& LOD, FKeep Keep)
	{
		TArray<TSharedPtr<FJsonValue>> Points;
		for (const FSkelMeshRenderSection& Section : LOD.RenderSections)
		{
			if (Section.HasClothingData() || Section.bDisabled)
			{
				continue;
			}
			for (uint32 v = Section.BaseVertexIndex; v < Section.BaseVertexIndex + Section.NumVertices; ++v)
			{
				if (Keep(Section, v))
				{
					const FVector3f& P = LOD.StaticVertexBuffers.PositionVertexBuffer.VertexPosition(v);
					for (float c : {P.X, P.Y, P.Z})
					{
						Points.Add(MakeShared<FJsonValueNumber>(FMath::RoundToFloat(c * 1000.f) / 1000.f));
					}
				}
			}
		}
		return Points;
	}

	const FSkeletalMeshLODRenderData* Lod0(USkeletalMesh* SkeletalMesh)
	{
		const FSkeletalMeshRenderData* R = SkeletalMesh ? SkeletalMesh->GetResourceForRendering() : nullptr;
		return R && R->LODRenderData.Num() > 0 ? &R->LODRenderData[0] : nullptr;
	}

	TSharedRef<FJsonObject> PointsJson(const TArray<TSharedPtr<FJsonValue>>& Points)
	{
		const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
		Obj->SetBoolField(TEXT("ok"), true);
		Obj->SetNumberField(TEXT("count"), Points.Num() / 3);
		Obj->SetArrayField(TEXT("xyz"), Points);
		return Obj;
	}
}

FString UHeroDynamicsTools::SkinPoints(USkeletalMesh* SkeletalMesh, const TArray<FName>& Region, float Dominance)
{
	const FSkeletalMeshLODRenderData* LOD = Lod0(SkeletalMesh);
	if (!LOD)
	{
		return Fail(TEXT("no skeletal mesh with LOD 0 render data"));
	}
	const FReferenceSkeleton& Skeleton = SkeletalMesh->GetRefSkeleton();
	const TSet<FName> Bones(Region);
	// the body's own surface: never a cloth section (otherwise the skin fit takes a dress for skin)
	return ToJson(PointsJson(SectionPoints(*LOD, [&](const FSkelMeshRenderSection& Section, uint32 v)
	{
		float Sum = 0.f, Mine = 0.f;
		for (uint32 k = 0; k < LOD->SkinWeightVertexBuffer.GetMaxBoneInfluences(); ++k)
		{
			const float W = LOD->SkinWeightVertexBuffer.GetBoneWeight(v, k);
			const uint32 Local = LOD->SkinWeightVertexBuffer.GetBoneIndex(v, k);
			if (W > 0.f && Section.BoneMap.IsValidIndex(Local))
			{
				Sum += W;
				Mine += Bones.Contains(Skeleton.GetBoneName(Section.BoneMap[Local])) ? W : 0.f;
			}
		}
		return Sum > 0.f && Mine / Sum >= Dominance;
	})));
}

FString UHeroDynamicsTools::GarmentPoints(USkeletalMesh* SkeletalMesh)
{
	if (!SkeletalMesh)
	{
		return Fail(TEXT("no skeletal mesh"));
	}
	// What Chaos simulates: each clothing asset's LOD 0 physical mesh (ChaosClothingSimulationSkeletalMesh.cpp:93),
	// not the render vertices mapped onto it, with each asset's own thickness and
	// physics asset (the cloth collides with it as well as with any added source, ChaosClothingSimulation.cpp:398)
	TArray<TSharedPtr<FJsonValue>> Assets;
	for (UClothingAssetBase* Base : SkeletalMesh->GetMeshClothingAssets())
	{
		const UClothingAssetCommon* Asset = Cast<UClothingAssetCommon>(Base);
		if (!Asset || Asset->LodData.Num() == 0)
		{
			continue;
		}
		const UChaosClothConfig* Config = nullptr;
		for (const TPair<FName, TObjectPtr<UClothConfigBase>>& Pair : Asset->ClothConfigs)
		{
			Config = Config ? Config : Cast<UChaosClothConfig>(Pair.Value.Get());
		}
		if (!Config)
		{
			return Fail(FString::Printf(TEXT("clothing asset %s has no Chaos config"), *Asset->GetName()));
		}
		const FClothPhysicalMeshData& Phys = Asset->LodData[0].PhysicalMeshData;
		const FPointWeightMap* MaxDistance = Phys.FindWeightMap(EWeightMapTargetCommon::MaxDistance);
		TArray<TSharedPtr<FJsonValue>> Xyz, Max;
		for (int32 i = 0; i < Phys.Vertices.Num(); ++i)
		{
			for (float c : {Phys.Vertices[i].X, Phys.Vertices[i].Y, Phys.Vertices[i].Z})
			{
				Xyz.Add(MakeShared<FJsonValueNumber>(FMath::RoundToFloat(c * 1000.f) / 1000.f));
			}
			const float M = MaxDistance && MaxDistance->Values.IsValidIndex(i) ? MaxDistance->Values[i] : 0.f;
			Max.Add(MakeShared<FJsonValueNumber>(FMath::RoundToFloat(M * 1000.f) / 1000.f));
		}
		const TSharedRef<FJsonObject> A = MakeShared<FJsonObject>();
		A->SetStringField(TEXT("name"), Asset->GetName());
		A->SetNumberField(TEXT("thickness_cm"), Config->CollisionThickness);
		// the triangles, three particle indices each: the edges the solver's springs are built on
		TArray<TSharedPtr<FJsonValue>> Tris;
		for (const uint32 Index : Phys.Indices)
		{
			Tris.Add(MakeShared<FJsonValueNumber>(Index));
		}
		A->SetArrayField(TEXT("indices"), Tris);
		A->SetStringField(TEXT("physics_asset"), Asset->PhysicsAsset ? Asset->PhysicsAsset->GetPathName() : FString());
		A->SetArrayField(TEXT("xyz"), Xyz);
		A->SetArrayField(TEXT("max_distance"), Max);
		Assets.Add(MakeShared<FJsonValueObject>(A));
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetArrayField(TEXT("assets"), Assets);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::SectionSkin(USkeletalMesh* SkeletalMesh, const TArray<FName>& Bones, float Dominance)
{
	FSkeletalMeshModel* const Model = SkeletalMesh ? SkeletalMesh->GetImportedModel() : nullptr;
	if (!Model || Model->LODModels.Num() == 0)
	{
		return Fail(TEXT("no skeletal mesh with an imported LOD 0 (editor data)"));
	}
	const FSkeletalMeshLODModel& Lod = Model->LODModels[0];
	const FReferenceSkeleton& Skeleton = SkeletalMesh->GetRefSkeleton();
	const TArray<FSkeletalMaterial>& Materials = SkeletalMesh->GetMaterials();
	const TSet<FName> Wanted(Bones);
	const auto Round = [](float c) { return MakeShared<FJsonValueNumber>(FMath::RoundToFloat(c * 1000.f) / 1000.f); };

	TArray<TSharedPtr<FJsonValue>> Sections;
	for (int32 s = 0; s < Lod.Sections.Num(); ++s)
	{
		const FSkelMeshSection& Section = Lod.Sections[s];
		const int32 NumVerts = Section.SoftVertices.Num();
		// the weight share on Bones and the most weighted bone, per section vertex (the factory's own weight read)
		TArray<float> Share;
		TArray<FName> Top;
		Share.Init(0.f, NumVerts);
		Top.Init(NAME_None, NumVerts);
		int32 Picked = 0;
		for (int32 v = 0; v < NumVerts; ++v)
		{
			const FSoftSkinVertex& V = Section.SoftVertices[v];
			float Sum = 0.f, Mine = 0.f, Best = 0.f;
			for (int32 k = 0; k < MAX_TOTAL_INFLUENCES; ++k)
			{
				const float W = (float)V.InfluenceWeights[k] / UE::AnimationCore::MaxRawBoneWeightFloat;
				if (W <= 0.f || !Section.BoneMap.IsValidIndex(V.InfluenceBones[k]))
				{
					continue;
				}
				const FName Bone = Skeleton.GetBoneName(Section.BoneMap[V.InfluenceBones[k]]);
				Sum += W;
				Mine += Wanted.Contains(Bone) ? W : 0.f;
				if (W > Best)
				{
					Best = W;
					Top[v] = Bone;
				}
			}
			Share[v] = Sum > 0.f ? Mine / Sum : 0.f;
			Picked += Share[v] >= Dominance ? 1 : 0;
		}
		// welded as the factory welds (within SMALL_NUMBER = 1e-8 cm, ClothingAssetFactory.cpp 369-382: below a float's
		// spacing at body-sized coordinates, so equal positions), and its degenerate-triangle refusal on the welded mesh
		TMap<FVector3f, int32> Weld;
		TArray<int32> Remap;
		Remap.SetNum(NumVerts);
		for (int32 v = 0; v < NumVerts; ++v)
		{
			const FVector3f& P = Section.SoftVertices[v].Position;
			const int32* Found = Weld.Find(P);
			Remap[v] = Found ? *Found : Weld.Add(P, v);
		}
		int32 Degenerate = 0;
		TArray<int32> Touching;
		for (uint32 t = 0; t < Section.NumTriangles; ++t)
		{
			int32 L[3];
			bool bTouches = false;
			for (int32 c = 0; c < 3; ++c)
			{
				L[c] = (int32)Lod.IndexBuffer[Section.BaseIndex + t * 3 + c] - (int32)Section.BaseVertexIndex;
				bTouches |= Share.IsValidIndex(L[c]) && Share[L[c]] >= Dominance;
			}
			if (!Share.IsValidIndex(L[0]) || !Share.IsValidIndex(L[1]) || !Share.IsValidIndex(L[2]))
			{
				continue;
			}
			const FVector3f A = Section.SoftVertices[Remap[L[0]]].Position;
			const FVector3f B = Section.SoftVertices[Remap[L[1]]].Position;
			const FVector3f C = Section.SoftVertices[Remap[L[2]]].Position;
			Degenerate += FVector3f::CrossProduct(B - A, C - A).SizeSquared() <= SMALL_NUMBER ? 1 : 0;
			if (bTouches)
			{
				Touching.Append(L, 3);
			}
		}
		const TSharedRef<FJsonObject> O = MakeShared<FJsonObject>();
		O->SetNumberField(TEXT("section"), s);
		O->SetNumberField(TEXT("material_index"), Section.MaterialIndex);
		const FSkeletalMaterial* Mat = Materials.IsValidIndex(Section.MaterialIndex) ? &Materials[Section.MaterialIndex] : nullptr;
		O->SetStringField(TEXT("material_slot"), Mat ? Mat->MaterialSlotName.ToString() : FString());
		O->SetStringField(TEXT("material"), Mat && Mat->MaterialInterface ? Mat->MaterialInterface->GetPathName() : FString());
		O->SetNumberField(TEXT("vertices"), NumVerts);
		O->SetNumberField(TEXT("triangles"), Section.NumTriangles);
		O->SetBoolField(TEXT("disabled"), Section.bDisabled);
		const UClothingAssetBase* Cloth = Section.HasClothingData()
			? SkeletalMesh->GetClothingAsset(Section.ClothingData.AssetGuid) : nullptr;
		O->SetStringField(TEXT("cloth_asset"), Cloth ? Cloth->GetName() : (Section.HasClothingData() ? TEXT("?") : TEXT("")));
		O->SetNumberField(TEXT("original_section"), Section.OriginalDataSectionIndex);
		O->SetNumberField(TEXT("chunked_parent"), Section.ChunkedParentSectionIndex);
		O->SetNumberField(TEXT("max_influences"), Section.MaxBoneInfluences);
		O->SetNumberField(TEXT("unique_positions"), Weld.Num());
		O->SetNumberField(TEXT("degenerate_triangles"), Degenerate);
		O->SetNumberField(TEXT("picked"), Picked);
		if (Picked > 0)
		{
			TArray<int32> Verts;
			TMap<int32, int32> Seen;
			for (const int32 v : Touching)
			{
				if (!Seen.Contains(v))
				{
					Seen.Add(v, Verts.Add(v));
				}
			}
			TArray<TSharedPtr<FJsonValue>> VJ, Xyz, ShareJ, TopJ, TriJ;
			for (const int32 v : Verts)
			{
				VJ.Add(MakeShared<FJsonValueNumber>(v));
				const FVector3f& P = Section.SoftVertices[v].Position;
				Xyz.Add(Round(P.X));
				Xyz.Add(Round(P.Y));
				Xyz.Add(Round(P.Z));
				ShareJ.Add(Round(Share[v]));
				TopJ.Add(MakeShared<FJsonValueString>(Top[v].ToString()));
			}
			for (const int32 v : Touching)
			{
				TriJ.Add(MakeShared<FJsonValueNumber>(v));
			}
			O->SetArrayField(TEXT("verts"), VJ);
			O->SetArrayField(TEXT("xyz"), Xyz);
			O->SetArrayField(TEXT("share"), ShareJ);
			O->SetArrayField(TEXT("top_bone"), TopJ);
			O->SetArrayField(TEXT("tris"), TriJ);
		}
		Sections.Add(MakeShared<FJsonValueObject>(O));
	}

	TArray<TSharedPtr<FJsonValue>> Assets;
	for (UClothingAssetBase* Base : SkeletalMesh->GetMeshClothingAssets())
	{
		const UClothingAssetCommon* Asset = Cast<UClothingAssetCommon>(Base);
		if (!Asset || Asset->LodData.Num() == 0)
		{
			continue;
		}
		const FClothPhysicalMeshData& Phys = Asset->LodData[0].PhysicalMeshData;
		int32 OnBones = 0;
		for (const FClothVertBoneData& B : Phys.BoneData)
		{
			float Sum = 0.f, Mine = 0.f;
			for (int32 k = 0; k < B.NumInfluences && k < MAX_TOTAL_INFLUENCES; ++k)
			{
				Sum += B.BoneWeights[k];
				Mine += Asset->UsedBoneNames.IsValidIndex(B.BoneIndices[k]) && Wanted.Contains(Asset->UsedBoneNames[B.BoneIndices[k]])
					? B.BoneWeights[k] : 0.f;
			}
			OnBones += Sum > 0.f && Mine / Sum >= Dominance ? 1 : 0;
		}
		const TSharedRef<FJsonObject> A = MakeShared<FJsonObject>();
		A->SetStringField(TEXT("name"), Asset->GetName());
		A->SetNumberField(TEXT("particles"), Phys.Vertices.Num());
		A->SetNumberField(TEXT("on_bones"), OnBones);
		Assets.Add(MakeShared<FJsonValueObject>(A));
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetArrayField(TEXT("sections"), Sections);
	Obj->SetArrayField(TEXT("assets"), Assets);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::ClothConfigs(USkeletalMesh* SkeletalMesh)
{
	if (!SkeletalMesh)
	{
		return Fail(TEXT("no skeletal mesh"));
	}
	const TSharedRef<FJsonObject> Assets = MakeShared<FJsonObject>();
	for (UClothingAssetBase* Base : SkeletalMesh->GetMeshClothingAssets())
	{
		const UClothingAssetCommon* Asset = Cast<UClothingAssetCommon>(Base);
		if (!Asset)
		{
			continue;
		}
		const TSharedRef<FJsonObject> Configs = MakeShared<FJsonObject>();
		for (const TPair<FName, TObjectPtr<UClothConfigBase>>& Pair : Asset->ClothConfigs)
		{
			const UClothConfigBase* Config = Pair.Value.Get();
			if (!Config)
			{
				continue;
			}
			const TSharedRef<FJsonObject> Props = MakeShared<FJsonObject>();
			for (TFieldIterator<FProperty> It(Config->GetClass()); It; ++It)
			{
				FString Text;
				It->ExportTextItem_Direct(Text, It->ContainerPtrToValuePtr<void>(Config), nullptr, nullptr, PPF_None);
				Props->SetStringField(It->GetName(), Text);
			}
			Configs->SetObjectField(Config->GetClass()->GetName(), Props);
		}
		Assets->SetObjectField(Asset->GetName(), Configs);
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetObjectField(TEXT("assets"), Assets);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::ClothSectionMotion(USkeletalMeshComponent* Mesh, float HemShare)
{
	if (!Mesh || !Mesh->GetSkinnedAsset() || !(HemShare > 0.f && HemShare <= 1.f))
	{
		return Fail(TEXT("needs a skeletal mesh and a hem share in (0, 1]"));
	}
	TArray<FVector3f> Final, Skinned;
	TArray<float> Cloth;
	FString Why;
	if (!FinalPositions(Mesh, Final, Why, &Skinned, &Cloth))
	{
		return Fail(Why);
	}
	const FSkeletalMeshLODRenderData& LOD = Mesh->GetSkeletalMeshRenderData()->LODRenderData[0];
	auto Vec = [](const FVector3f& P) {
		return TArray<TSharedPtr<FJsonValue>>{MakeShared<FJsonValueNumber>(P.X), MakeShared<FJsonValueNumber>(P.Y),
		                                      MakeShared<FJsonValueNumber>(P.Z)};
	};
	TArray<TSharedPtr<FJsonValue>> Sections;
	for (int32 s = 0; s < LOD.RenderSections.Num(); ++s)
	{
		const FSkelMeshRenderSection& Section = LOD.RenderSections[s];
		if (!Section.HasClothingData() || Section.ClothMappingDataLODs.Num() == 0)
		{
			continue;
		}
		const FSectionReach& Reach = SectionReach(Mesh, LOD, s);
		// (reach, vertex) of every vertex the simulation moves; a pinned one is the skin (as MeasureClothPenetration)
		TArray<TPair<float, int32>> Moving;
		int32 Pinned = 0;
		for (int32 i = 0; i < (int32)Section.NumVertices; ++i)
		{
			const int32 v = Section.BaseVertexIndex + i;
			if (!Final.IsValidIndex(v) || Cloth[v] <= 0.f)
			{
				continue;
			}
			const float R = Reach.Reach.IsValidIndex(i) ? Reach.Reach[i] : 0.f;
			if (R < HeroDynamics::PinnedReachCm)
			{
				++Pinned;
				continue;
			}
			Moving.Emplace(R, v);
		}
		const TSharedRef<FJsonObject> S = MakeShared<FJsonObject>();
		S->SetNumberField(TEXT("section"), s);
		S->SetStringField(TEXT("asset"), Reach.Asset);
		S->SetNumberField(TEXT("moving"), Moving.Num());
		S->SetNumberField(TEXT("pinned"), Pinned);
		if (Moving.Num() > 0)
		{
			FVector3f SumF = FVector3f::ZeroVector, SumS = FVector3f::ZeroVector;
			for (const TPair<float, int32>& M : Moving)
			{
				SumF += Final[M.Value];
				SumS += Skinned[M.Value];
			}
			S->SetArrayField(TEXT("mean_final"), Vec(SumF / (float)Moving.Num()));
			S->SetArrayField(TEXT("mean_skinned"), Vec(SumS / (float)Moving.Num()));
			// the hem: the largest reaches first, ties by vertex, so it is the same vertices every frame
			Moving.Sort([](const TPair<float, int32>& A, const TPair<float, int32>& B) {
				return A.Key != B.Key ? A.Key > B.Key : A.Value < B.Value;
			});
			const int32 Hem = FMath::Clamp(FMath::CeilToInt(HemShare * (float)Moving.Num()), 1, Moving.Num());
			FVector3f HemF = FVector3f::ZeroVector, HemS = FVector3f::ZeroVector;
			for (int32 k = 0; k < Hem; ++k)
			{
				HemF += Final[Moving[k].Value];
				HemS += Skinned[Moving[k].Value];
			}
			S->SetNumberField(TEXT("hem"), Hem);
			S->SetNumberField(TEXT("hem_min_reach_cm"), Moving[Hem - 1].Key);
			S->SetArrayField(TEXT("hem_final"), Vec(HemF / (float)Hem));
			S->SetArrayField(TEXT("hem_skinned"), Vec(HemS / (float)Hem));
			// the hem's two halves across the component's X (the body's left-right axis, the mesh facing +Y), split
			// at the hem's skinned mean: two sides drawn in toward each other cancel in the whole hem's mean
			const float MidX = HemS.X / (float)Hem;
			FVector3f SideF[2] = {FVector3f::ZeroVector, FVector3f::ZeroVector};
			FVector3f SideS[2] = {FVector3f::ZeroVector, FVector3f::ZeroVector};
			int32 SideN[2] = {0, 0};
			for (int32 k = 0; k < Hem; ++k)
			{
				const int32 v = Moving[k].Value;
				const int32 Side = Skinned[v].X < MidX ? 0 : 1;
				SideF[Side] += Final[v];
				SideS[Side] += Skinned[v];
				++SideN[Side];
			}
			TArray<TSharedPtr<FJsonValue>> Sides;
			for (int32 Side = 0; Side < 2; ++Side)
			{
				if (SideN[Side] == 0)
				{
					continue;
				}
				const TSharedRef<FJsonObject> H = MakeShared<FJsonObject>();
				H->SetNumberField(TEXT("count"), SideN[Side]);
				H->SetArrayField(TEXT("final"), Vec(SideF[Side] / (float)SideN[Side]));
				H->SetArrayField(TEXT("skinned"), Vec(SideS[Side] / (float)SideN[Side]));
				Sides.Add(MakeShared<FJsonValueObject>(H));
			}
			S->SetArrayField(TEXT("hem_sides"), Sides);
		}
		Sections.Add(MakeShared<FJsonValueObject>(S));
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetArrayField(TEXT("sections"), Sections);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::ClothRuntimeState(USkeletalMeshComponent* Mesh, bool bParticles)
{
	USkeletalMesh* SkelMesh = Mesh ? Mesh->GetSkeletalMeshAsset() : nullptr;
	if (!SkelMesh)
	{
		return Fail(TEXT("no skeletal mesh"));
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	if (UClothingSimulationInteractor* Sim = Mesh->GetClothingSimulationInteractor())
	{
		// the simulation's own counts as of its last update (ClothingSimulationInteractor.h: Last* members)
		const TSharedRef<FJsonObject> S = MakeShared<FJsonObject>();
		S->SetNumberField(TEXT("cloths"), Sim->GetNumCloths());
		S->SetNumberField(TEXT("kinematic"), Sim->GetNumKinematicParticles());
		S->SetNumberField(TEXT("dynamic"), Sim->GetNumDynamicParticles());
		S->SetNumberField(TEXT("iterations"), Sim->GetNumIterations());
		S->SetNumberField(TEXT("substeps"), Sim->GetNumSubsteps());
		Obj->SetObjectField(TEXT("sim"), S);
	}
	// The running solver's own values, read from its config and its last update: the interactor's Last* counts above
	// are a snapshot from the simulation's last ResetStats (Initialize / RefreshClothConfig,
	// ChaosClothingSimulation.cpp ResetStats), so they never show a setter that ran after it.
PRAGMA_DISABLE_DEPRECATION_WARNINGS  // Chaos::FClothingSimulation is deprecated in 5.7 and still what the engine runs
	for (FClothingSimulationInstance& Instance : Mesh->GetClothingSimulationInstances())
	{
		IClothingSimulationInterface* Base = Instance.GetClothingSimulation();
		// the engine's own interactor makes this cast (ChaosClothingSimulationInteractor.cpp Sync)
		Chaos::FClothingSimulationSolver* Solver = Base && Cast<UChaosClothingSimulationInteractor>(
			Instance.GetClothingSimulationInteractor()) ? static_cast<Chaos::FClothingSimulation*>(Base)->GetSolver() : nullptr;
		if (Solver)
		{
			const TSharedRef<FJsonObject> S = MakeShared<FJsonObject>();
			S->SetNumberField(TEXT("config_iterations"), Solver->GetNumIterations());
			S->SetNumberField(TEXT("config_max_iterations"), Solver->GetMaxNumIterations());
			S->SetNumberField(TEXT("config_substeps"), Solver->GetNumSubsteps());
			S->SetNumberField(TEXT("used_iterations"), Solver->GetNumUsedIterations());
			S->SetNumberField(TEXT("used_substeps"), Solver->GetNumUsedSubsteps());
			S->SetNumberField(TEXT("delta_time"), Solver->GetDeltaTime());
			TArray<TSharedPtr<FJsonValue>> Cloths;
			for (const Chaos::FClothingSimulationCloth* Cloth : Solver->GetCloths())
			{
				const Chaos::FClothingSimulationConfig* Config = Cloth ? Cloth->GetConfig() : nullptr;
				if (!Config)
				{
					continue;
				}
				using FCloth = Chaos::FClothingSimulationCloth;
				const Chaos::Softs::FCollectionPropertyConstFacade& P = Config->GetProperties(0);
				const TSharedRef<FJsonObject> C = MakeShared<FJsonObject>();
				// a key the config does not hold reads -1 / absent: a setter of it does nothing (SafeSet)
				C->SetNumberField(TEXT("friction"), P.GetValue<float>(FCloth::FrictionCoefficientName, -1.f));
				C->SetNumberField(TEXT("thickness"), P.GetValue<float>(FCloth::CollisionThicknessName, -1.f));
				C->SetBoolField(TEXT("ccd"), P.GetValue<bool>(FCloth::UseCCDName, false));
				C->SetBoolField(TEXT("has_tether_stiffness"),
				                P.GetKeyIndex(Chaos::Softs::FPBDLongRangeConstraints::TetherStiffnessName.ToString()) != INDEX_NONE);
				const FVector2f Tether = P.GetWeightedFloatValue(Chaos::Softs::FPBDLongRangeConstraints::TetherStiffnessName, -1.f);
				const FVector2f TetherScale = P.GetWeightedFloatValue(Chaos::Softs::FPBDLongRangeConstraints::TetherScaleName, -1.f);
				C->SetNumberField(TEXT("tether_stiffness_low"), Tether.X);
				C->SetNumberField(TEXT("tether_stiffness_high"), Tether.Y);
				C->SetNumberField(TEXT("tether_scale_low"), TetherScale.X);
				C->SetNumberField(TEXT("tether_scale_high"), TetherScale.Y);
				C->SetNumberField(TEXT("active_kinematic"), Cloth->GetNumActiveKinematicParticles());
				C->SetNumberField(TEXT("active_dynamic"), Cloth->GetNumActiveDynamicParticles());
				// which clothing asset this cloth runs (FClothingSimulation makes skeletal-mesh adapters only,
				// ChaosClothingSimulation.cpp CreateActor), and the per-cloth values the interactor's setters write
				// (ChaosClothingSimulationInteractor.cpp 55-210) as the cloth re-reads them each update
				// (ChaosClothingSimulationCloth.cpp 1183-1225): what is in force, not what was asked
				const Chaos::FClothingSimulationSkeletalMesh* Skel =
					static_cast<const Chaos::FClothingSimulationSkeletalMesh*>(Cloth->GetMesh());
				const UClothingAssetCommon* RunAsset = Skel ? Skel->GetAsset() : nullptr;
				C->SetStringField(TEXT("asset"), RunAsset ? RunAsset->GetName() : FString());
				C->SetNumberField(TEXT("damping"), P.GetValue<float>(FCloth::DampingCoefficientName, -1.f));
				C->SetNumberField(TEXT("local_damping"), P.GetValue<float>(FCloth::LocalDampingCoefficientName, -1.f));
				C->SetNumberField(TEXT("gravity_scale"), P.GetValue<float>(FCloth::GravityScaleName, -1.f));
				C->SetBoolField(TEXT("gravity_override"), P.GetValue<bool>(FCloth::UseGravityOverrideName, false));
				const FVector3f Linear = P.GetValue<FVector3f>(FCloth::LinearVelocityScaleName, FVector3f(-1.f));
				C->SetArrayField(TEXT("linear_velocity_scale"), TArray<TSharedPtr<FJsonValue>>{
					MakeShared<FJsonValueNumber>(Linear.X), MakeShared<FJsonValueNumber>(Linear.Y),
					MakeShared<FJsonValueNumber>(Linear.Z)});
				C->SetNumberField(TEXT("angular_velocity_scale"), P.GetValue<float>(FCloth::AngularVelocityScaleName, -1.f));
				C->SetNumberField(TEXT("fictitious_angular_scale"),
				                  P.GetValue<float>(FCloth::FictitiousAngularScaleName, -1.f));
				// mass is intrinsic and not animatable (ChaosClothingSimulationConfig.cpp 79-81): set when the cloth is
				// added (ChaosClothingSimulationCloth.cpp 303-332), reported, never settable here
				C->SetNumberField(TEXT("mass_mode"), P.GetValue<int32>(FCloth::MassModeName, -1));
				C->SetNumberField(TEXT("mass_value"), P.GetValue<float>(FCloth::MassValueName, -1.f));
				C->SetBoolField(TEXT("point_based_wind"), P.GetValue<bool>(FCloth::UsePointBasedWindModelName, false));
				// a weighted property only where the asset's config made it (ChaosClothingSimulationConfig.cpp 85-155):
				// absent, its setter changes nothing
				const auto Weighted = [&P, &C](const TCHAR* Field, const FName& Key)
				{
					if (P.GetKeyNameIndex(Key) != INDEX_NONE)
					{
						const FVector2f V = P.GetWeightedFloatValue(Key, -1.f);
						C->SetArrayField(Field, TArray<TSharedPtr<FJsonValue>>{MakeShared<FJsonValueNumber>(V.X),
						                                                         MakeShared<FJsonValueNumber>(V.Y)});
					}
				};
				Weighted(TEXT("edge_stiffness"), Chaos::Softs::FPBDEdgeSpringConstraints::EdgeSpringStiffnessName);
				Weighted(TEXT("bending_spring_stiffness"), Chaos::Softs::FPBDBendingSpringConstraints::BendingSpringStiffnessName);
				Weighted(TEXT("bending_element_stiffness"), Chaos::Softs::FPBDBendingConstraints::BendingElementStiffnessName);
				Weighted(TEXT("area_stiffness"), Chaos::Softs::FPBDAreaSpringConstraints::AreaSpringStiffnessName);
				Weighted(TEXT("tether_stiffness"), Chaos::Softs::FPBDLongRangeConstraints::TetherStiffnessName);
				Weighted(TEXT("tether_scale"), Chaos::Softs::FPBDLongRangeConstraints::TetherScaleName);
				Weighted(TEXT("anim_drive_stiffness"), Chaos::Softs::FPBDAnimDriveConstraint::AnimDriveStiffnessName);
				Weighted(TEXT("anim_drive_damping"), Chaos::Softs::FPBDAnimDriveConstraint::AnimDriveDampingName);
				// the running asset's weight maps a weighted property reads (FClothingSimulationSkeletalMesh::
				// GetWeightMaps hands the LOD 0 physical maps to the constraints when the cloth is made): an anim
				// drive range with no painted map is uniform at its low end (PBDWeightMap.h 163-192), and a painted
				// map under the authored [0, 1] drives at full where it is 1
				if (RunAsset && RunAsset->LodData.Num() > 0)
				{
					const TSharedRef<FJsonObject> Maps = MakeShared<FJsonObject>();
					const FClothPhysicalMeshData& RunPhys = RunAsset->LodData[0].PhysicalMeshData;
					for (const TPair<const TCHAR*, EWeightMapTargetCommon> Target : {
					         TPair<const TCHAR*, EWeightMapTargetCommon>(TEXT("anim_drive_stiffness"), EWeightMapTargetCommon::AnimDriveStiffness),
					         TPair<const TCHAR*, EWeightMapTargetCommon>(TEXT("anim_drive_damping"), EWeightMapTargetCommon::AnimDriveDamping_DEPRECATED),
					         TPair<const TCHAR*, EWeightMapTargetCommon>(TEXT("backstop_distance"), EWeightMapTargetCommon::BackstopDistance),
					         TPair<const TCHAR*, EWeightMapTargetCommon>(TEXT("backstop_radius"), EWeightMapTargetCommon::BackstopRadius)})
					{
						Maps->SetObjectField(Target.Key, HeroDynamics::WeightMapStats(RunPhys.FindWeightMap(Target.Value),
						                                                              RunPhys.Vertices.Num()));
					}
					C->SetObjectField(TEXT("weight_maps"), Maps);
				}
				Cloths.Add(MakeShared<FJsonValueObject>(C));
			}
			S->SetArrayField(TEXT("cloths"), Cloths);
			Obj->SetObjectField(TEXT("solver"), S);
		}
	}
PRAGMA_ENABLE_DEPRECATION_WARNINGS
	const float Scale = Mesh->GetClothMaxDistanceScale();
	Obj->SetNumberField(TEXT("max_distance_scale"), Scale);
	Obj->SetNumberField(TEXT("predicted_lod"), Mesh->GetPredictedLODLevel());
	const TArray<FTransform>& CS = Mesh->GetComponentSpaceTransforms();
	const TArray<FMatrix44f>& RefInv = SkelMesh->GetRefBasesInvMatrix();
	// the simulated particles, keyed by the asset's index on the mesh (FinalPositions reads the same map): only with
	// particles asked for, and only while the cloth renders (reading it makes the mesh wait on its cloth task)
	const TMap<int32, FClothSimulData>* SimData = bParticles && Mesh->ClothBlendWeight > 0.f
		? &Mesh->GetCurrentClothingData_GameThread() : nullptr;
	TArray<TSharedPtr<FJsonValue>> Assets;
	const TArray<TObjectPtr<UClothingAssetBase>>& MeshAssets = SkelMesh->GetMeshClothingAssets();
	for (int32 AssetIndex = 0; AssetIndex < MeshAssets.Num(); ++AssetIndex)
	{
		const UClothingAssetCommon* Asset = Cast<UClothingAssetCommon>(MeshAssets[AssetIndex]);
		if (!Asset || Asset->LodData.Num() == 0)
		{
			continue;
		}
		const FClothPhysicalMeshData& Phys = Asset->LodData[0].PhysicalMeshData;
		const FPointWeightMap* MaxDistance = Phys.FindWeightMap(EWeightMapTargetCommon::MaxDistance);
		const TSharedRef<FJsonObject> A = MakeShared<FJsonObject>();
		A->SetStringField(TEXT("name"), Asset->GetName());
		A->SetStringField(TEXT("physics_asset"), Asset->PhysicsAsset ? Asset->PhysicsAsset->GetPathName() : FString());
		A->SetNumberField(TEXT("physics_asset_bodies"), Asset->PhysicsAsset ? Asset->PhysicsAsset->SkeletalBodySetups.Num() : 0);
		A->SetNumberField(TEXT("particles"), Phys.Vertices.Num());
		auto CountTethers = [](const FClothTetherData& T) {
			int32 N = 0;
			for (const TArray<TTuple<int32, int32, float>>& Batch : T.Tethers)
			{
				N += Batch.Num();
			}
			return N;
		};
		A->SetNumberField(TEXT("tethers_euclidean"), CountTethers(Phys.EuclideanTethers));
		A->SetNumberField(TEXT("tethers_geodesic"), CountTethers(Phys.GeodesicTethers));
		const UChaosClothConfig* Config = nullptr;
		for (const TPair<FName, TObjectPtr<UClothConfigBase>>& Pair : Asset->ClothConfigs)
		{
			Config = Config ? Config : Cast<UChaosClothConfig>(Pair.Value.Get());
		}
		if (Config)
		{
			const TSharedRef<FJsonObject> Au = MakeShared<FJsonObject>();
			Au->SetNumberField(TEXT("tether_stiffness_low"), Config->TetherStiffness.Low);
			Au->SetNumberField(TEXT("tether_stiffness_high"), Config->TetherStiffness.High);
			Au->SetNumberField(TEXT("tether_scale_low"), Config->TetherScale.Low);
			Au->SetNumberField(TEXT("tether_scale_high"), Config->TetherScale.High);
			Au->SetBoolField(TEXT("geodesic"), Config->bUseGeodesicDistance);
			Au->SetNumberField(TEXT("friction"), Config->FrictionCoefficient);
			Au->SetBoolField(TEXT("ccd"), Config->bUseCCD);
			Au->SetNumberField(TEXT("thickness"), Config->CollisionThickness);
			Au->SetNumberField(TEXT("anim_drive_stiffness_low"), Config->AnimDriveStiffness.Low);
			Au->SetNumberField(TEXT("anim_drive_stiffness_high"), Config->AnimDriveStiffness.High);
			A->SetObjectField(TEXT("authored"), Au);
		}
		int32 Kinematic = 0;
		TArray<TSharedPtr<FJsonValue>> Xyz, Max;
		for (int32 i = 0; i < Phys.Vertices.Num(); ++i)
		{
			const float M = (MaxDistance && MaxDistance->Values.IsValidIndex(i) ? MaxDistance->Values[i] : 0.f) * Scale;
			Kinematic += M < HeroDynamics::PinnedReachCm ? 1 : 0;
			if (!bParticles)
			{
				continue;
			}
			// the particle's animated position: its physical-mesh vertex skinned by its own weights (RefToLocal =
			// RefBasesInv x component-space bone, as USkinnedMeshComponent caches it)
			FVector3f P = FVector3f::ZeroVector;
			float W = 0.f;
			if (Phys.BoneData.IsValidIndex(i))
			{
				const FClothVertBoneData& B = Phys.BoneData[i];
				for (int32 k = 0; k < B.NumInfluences; ++k)
				{
					const int32 Used = B.BoneIndices[k];
					const int32 Bone = Asset->UsedBoneIndices.IsValidIndex(Used) ? Asset->UsedBoneIndices[Used] : INDEX_NONE;
					if (!CS.IsValidIndex(Bone) || !RefInv.IsValidIndex(Bone) || B.BoneWeights[k] <= 0.f)
					{
						continue;
					}
					const FMatrix44f RefToLocal = RefInv[Bone] * FMatrix44f(CS[Bone].ToMatrixWithScale());
					P += RefToLocal.TransformPosition(Phys.Vertices[i]) * B.BoneWeights[k];
					W += B.BoneWeights[k];
				}
			}
			P = W > 0.f ? P / W : Phys.Vertices[i];
			for (float c : {P.X, P.Y, P.Z})
			{
				Xyz.Add(MakeShared<FJsonValueNumber>(FMath::RoundToFloat(c * 100.f) / 100.f));
			}
			Max.Add(MakeShared<FJsonValueNumber>(FMath::RoundToFloat(M * 100.f) / 100.f));
		}
		A->SetNumberField(TEXT("kinematic"), Kinematic);
		if (bParticles)
		{
			A->SetArrayField(TEXT("xyz"), Xyz);
			A->SetArrayField(TEXT("max_distance"), Max);
			// where the simulation has each particle this frame, component space (the same transform FinalPositions
			// applies before the render mapping), in physical-mesh order like xyz; absent when there is no LOD 0
			// simulation this frame
			const FClothSimulData* Sim = SimData ? SimData->Find(AssetIndex) : nullptr;
			if (Sim && Sim->LODIndex == 0 && Sim->Positions.Num() == Phys.Vertices.Num())
			{
				const FMatrix44f ClothToLocal(Sim->ComponentRelativeTransform.ToMatrixWithScale());
				TArray<TSharedPtr<FJsonValue>> SimXyz;
				for (const FVector3f& Q : Sim->Positions)
				{
					const FVector3f P = ClothToLocal.TransformPosition(Q);
					for (float c : {P.X, P.Y, P.Z})
					{
						SimXyz.Add(MakeShared<FJsonValueNumber>(FMath::RoundToFloat(c * 100.f) / 100.f));
					}
				}
				A->SetArrayField(TEXT("sim_xyz"), SimXyz);
			}
		}
		Assets.Add(MakeShared<FJsonValueObject>(A));
	}
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetArrayField(TEXT("assets"), Assets);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::SetClothMaxDistances(USkeletalMesh* SkeletalMesh, const FString& AssetName,
                                                 const TArray<int32>& Particles, const TArray<float>& Values)
{
	if (!SkeletalMesh)
	{
		return Fail(TEXT("no skeletal mesh"));
	}
	if (Particles.Num() == 0 || Particles.Num() != Values.Num())
	{
		return Fail(TEXT("needs one value per particle, at least one"));
	}
	UClothingAssetCommon* Asset = nullptr;
	for (UClothingAssetBase* Base : SkeletalMesh->GetMeshClothingAssets())
	{
		UClothingAssetCommon* Common = Cast<UClothingAssetCommon>(Base);
		Asset = !Asset && Common && Common->GetName() == AssetName ? Common : Asset;
	}
	if (!Asset || Asset->LodData.Num() == 0)
	{
		return Fail(FString::Printf(TEXT("no clothing asset %s with a LOD 0 on this mesh"), *AssetName));
	}
	FClothLODDataCommon& Lod = Asset->LodData[0];
	FClothPhysicalMeshData& Phys = Lod.PhysicalMeshData;
	FPointWeightMap* Map = Phys.FindWeightMap(EWeightMapTargetCommon::MaxDistance);
	const int32 N = Phys.Vertices.Num();
	if (!Map || Map->Values.Num() != N)
	{
		return Fail(FString::Printf(TEXT("%s has no max distance map over its %d particles"), *AssetName, N));
	}
	for (int32 k = 0; k < Particles.Num(); ++k)
	{
		if (!Map->Values.IsValidIndex(Particles[k]) || !FMath::IsFinite(Values[k]) || Values[k] < 0.f)
		{
			return Fail(FString::Printf(TEXT("particle %d / value %f: an index under %d and a finite value >= 0"),
			                            Particles[k], Values[k], N));
		}
	}
	auto CountKinematic = [&Phys]() {           // found again each time: Apply rebuilds the physical maps
		int32 K = 0;
		if (const FPointWeightMap* M = Phys.FindWeightMap(EWeightMapTargetCommon::MaxDistance))
		{
			for (float V : M->Values)
			{
				K += V < HeroDynamics::PinnedReachCm ? 1 : 0;
			}
		}
		return K;
	};
	const int32 KinematicBefore = CountKinematic();
	Asset->Modify();
	SkeletalMesh->Modify();
	// the editor's painting mask, when the asset has an enabled one: Apply pushes the masks over the physical maps
	// (FClothLODDataCommon::PushWeightsToMesh clears them first), so a physical-only edit would be lost at the next
	// Apply. An asset with no mask (an import) keeps its physical maps: pushing would clear them.
	FPointWeightMap* Mask = nullptr;
	for (FPointWeightMap& M : Lod.PointWeightMaps)
	{
		Mask = !Mask && M.bEnabled && M.CurrentTarget == (uint8)EWeightMapTargetCommon::MaxDistance && M.Values.Num() == N
			? &M : Mask;
	}
	TArray<TSharedPtr<FJsonValue>> Changed;
	for (int32 k = 0; k < Particles.Num(); ++k)
	{
		const TSharedRef<FJsonObject> C = MakeShared<FJsonObject>();
		C->SetNumberField(TEXT("particle"), Particles[k]);
		C->SetNumberField(TEXT("before"), Map->Values[Particles[k]]);
		C->SetNumberField(TEXT("after"), Values[k]);
		Changed.Add(MakeShared<FJsonValueObject>(C));
		Map->Values[Particles[k]] = Values[k];
		if (Mask)
		{
			Mask->Values[Particles[k]] = Values[k];
		}
	}
	if (Mask)
	{
		Asset->ApplyParameterMasks(true);
	}
	else
	{
		// what ApplyParameterMasks(true) does after its push: the cached data that depends on the max distances, and
		// which render vertices the simulation moves (a render vertex mapped only onto kinematic particles is fixed)
		Asset->InvalidateFlaggedCachedData(EClothingCachedDataFlagsCommon::InverseMasses | EClothingCachedDataFlagsCommon::Tethers);
		if (FSkeletalMeshModel* const Resource = SkeletalMesh->GetImportedModel())
		{
			FScopedSkeletalMeshPostEditChange ScopedPostEditChange(SkeletalMesh);
			SkeletalMesh->PreEditChange(nullptr);
			for (FSkeletalMeshLODModel& LodModel : Resource->LODModels)
			{
				for (FSkelMeshSection& Section : LodModel.Sections)
				{
					if (!Section.HasClothingData() ||
					    Cast<UClothingAssetCommon>(SkeletalMesh->GetClothingAsset(Section.ClothingData.AssetGuid)) != Asset ||
					    !Asset->LodData.IsValidIndex(Section.ClothingData.AssetLodIndex))
					{
						continue;
					}
					const FClothLODDataCommon& Datum = Asset->LodData[Section.ClothingData.AssetLodIndex];
					const FPointWeightMap* const MaxDistances = Datum.PhysicalMeshData.FindWeightMap(EWeightMapTargetCommon::MaxDistance);
					for (TArray<FMeshToMeshVertData>& Mapping : Section.ClothMappingDataLODs)
					{
						ClothingMeshUtils::ComputeVertexContributions(Mapping, MaxDistances, Datum.bSmoothTransition,
						                                              Datum.bUseMultipleInfluences);
					}
				}
			}
			SkeletalMesh->InvalidateDeriveDataCacheGUID();
		}
	}
	Asset->MarkPackageDirty();
	SkeletalMesh->MarkPackageDirty();
	auto CountTethers = [](const FClothTetherData& T) {
		int32 Count = 0;
		for (const TArray<TTuple<int32, int32, float>>& Batch : T.Tethers)
		{
			Count += Batch.Num();
		}
		return Count;
	};
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetStringField(TEXT("asset"), Asset->GetName());
	Obj->SetStringField(TEXT("via"), Mask ? TEXT("mask") : TEXT("physical"));
	Obj->SetArrayField(TEXT("changed"), Changed);
	Obj->SetNumberField(TEXT("kinematic_before"), KinematicBefore);
	Obj->SetNumberField(TEXT("kinematic_after"), CountKinematic());
	Obj->SetNumberField(TEXT("tethers_geodesic"), CountTethers(Asset->LodData[0].PhysicalMeshData.GeodesicTethers));
	Obj->SetNumberField(TEXT("tethers_euclidean"), CountTethers(Asset->LodData[0].PhysicalMeshData.EuclideanTethers));
	return ToJson(Obj);
}

TSharedRef<FJsonObject> HeroDynamics::WeightMapStats(const FPointWeightMap* Map, int32 NumParticles)
{
	const TSharedRef<FJsonObject> O = MakeShared<FJsonObject>();
	O->SetBoolField(TEXT("present"), Map != nullptr);
	O->SetNumberField(TEXT("particles"), NumParticles);
	const int32 N = Map ? Map->Values.Num() : 0;
	O->SetNumberField(TEXT("values"), N);
	int32 NonZero = 0;
	float Lo = 0.f, Hi = 0.f;
	for (int32 i = 0; i < N; ++i)
	{
		const float V = Map->Values[i];
		NonZero += V > 0.f ? 1 : 0;
		Lo = i == 0 ? V : FMath::Min(Lo, V);
		Hi = i == 0 ? V : FMath::Max(Hi, V);
	}
	O->SetNumberField(TEXT("nonzero"), NonZero);
	O->SetNumberField(TEXT("min"), Lo);
	O->SetNumberField(TEXT("max"), Hi);
	return O;
}

FString UHeroDynamicsTools::SetClothWeightMap(USkeletalMesh* SkeletalMesh, const FString& AssetName, const FString& Target,
                                              const TArray<float>& Values, bool bReplace)
{
	if (!SkeletalMesh)
	{
		return Fail(TEXT("no skeletal mesh"));
	}
	if (!SkeletalMesh->GetPathName().StartsWith(TEXT("/Game/MT/")))
	{
		return Fail(FString::Printf(TEXT("refused: %s is not a project-owned mesh under /Game/MT/"), *SkeletalMesh->GetPathName()));
	}
	EWeightMapTargetCommon Which;
	if (Target == TEXT("AnimDriveStiffness"))
	{
		Which = EWeightMapTargetCommon::AnimDriveStiffness;
	}
	else if (Target == TEXT("AnimDriveDamping"))
	{
		// the Chaos target of this value is named AnimDriveDamping (ChaosWeightMapTarget.h 20): the map name the anim
		// drive's damping looks up (ChaosClothingSimulationConfig.cpp 154)
		Which = EWeightMapTargetCommon::AnimDriveDamping_DEPRECATED;
	}
	else
	{
		return Fail(FString::Printf(TEXT("target %s: AnimDriveStiffness or AnimDriveDamping"), *Target));
	}
	UClothingAssetCommon* Asset = nullptr;
	for (UClothingAssetBase* Base : SkeletalMesh->GetMeshClothingAssets())
	{
		UClothingAssetCommon* Common = Cast<UClothingAssetCommon>(Base);
		Asset = !Asset && Common && Common->GetName() == AssetName ? Common : Asset;
	}
	if (!Asset || Asset->LodData.Num() == 0)
	{
		return Fail(FString::Printf(TEXT("no clothing asset %s with a LOD 0 on this mesh"), *AssetName));
	}
	FClothLODDataCommon& Lod = Asset->LodData[0];
	FClothPhysicalMeshData& Phys = Lod.PhysicalMeshData;
	const int32 N = Phys.Vertices.Num();
	if (Values.Num() != 0 && Values.Num() != N)
	{
		return Fail(FString::Printf(TEXT("%d values for %s's %d particles (one each, or none to empty the map)"),
		                            Values.Num(), *AssetName, N));
	}
	for (int32 i = 0; i < Values.Num(); ++i)
	{
		if (!FMath::IsFinite(Values[i]) || Values[i] < 0.f || Values[i] > 1.f)
		{
			return Fail(FString::Printf(TEXT("value %d is %f: weights are finite and in 0..1"), i, Values[i]));
		}
	}
	const FPointWeightMap* Current = Phys.FindWeightMap(Which);
	const TSharedRef<FJsonObject> Before = HeroDynamics::WeightMapStats(Current, N);
	bool bPainted = false;
	for (int32 i = 0; Current && Current->Values.Num() == N && i < N; ++i)
	{
		bPainted |= Current->Values[i] > 0.f;
	}
	if (bPainted && !bReplace)
	{
		// a map this tool did not paint (a converted asset's own) is kept: the caller names the ones it painted
		return Fail(FString::Printf(TEXT("%s already has a painted %s map (%d particles above 0): not replaced (bReplace "
		                                 "false)"), *AssetName, *Target, (int32)Before->GetNumberField(TEXT("nonzero"))));
	}
	Asset->Modify();
	SkeletalMesh->Modify();
	Phys.FindOrAddWeightMap(Which).Values = Values;
	// the editor's painting masks, when the LOD is mask-driven: the next ApplyParameterMasks rebuilds the physical maps
	// from the enabled masks alone, in order (ClothLODData.cpp 70-81: the last enabled mask of a target wins), so every
	// mask of the target carries the same values (or, emptying, every one is removed)
	const TCHAR* MaskWas = TEXT("none");
	bool bMaskDriven = false;
	int32 Masks = 0;
	for (int32 m = Lod.PointWeightMaps.Num() - 1; m >= 0; --m)
	{
		FPointWeightMap& M = Lod.PointWeightMaps[m];
		bMaskDriven |= M.bEnabled;
		if (M.CurrentTarget != (uint8)Which)
		{
			continue;
		}
		++Masks;
		if (Values.Num() == 0)
		{
			Lod.PointWeightMaps.RemoveAt(m);
			MaskWas = TEXT("removed");
		}
		else
		{
			M.Values = Values;
			M.bEnabled = true;
			MaskWas = TEXT("set");
		}
	}
	if (Masks == 0 && Values.Num() > 0 && bMaskDriven)
	{
		FPointWeightMap& Added = Lod.PointWeightMaps.AddDefaulted_GetRef();
		Added.Values = Values;
		Added.CurrentTarget = (uint8)Which;
		Added.bEnabled = true;
		MaskWas = TEXT("added");
	}
	Asset->MarkPackageDirty();
	SkeletalMesh->MarkPackageDirty();
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetStringField(TEXT("asset"), Asset->GetName());
	Obj->SetStringField(TEXT("target"), Target);
	Obj->SetNumberField(TEXT("particles"), N);
	Obj->SetObjectField(TEXT("before"), Before);
	Obj->SetObjectField(TEXT("after"), HeroDynamics::WeightMapStats(Phys.FindWeightMap(Which), N));
	Obj->SetStringField(TEXT("mask"), MaskWas);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::SetVertexOffsets(USkeletalMeshComponent* Mesh, int32 SetId, const TArray<FVector>& Positions,
                                             const TArray<FVector>& Offsets, float MatchCm)
{
	if (!Mesh || !Mesh->GetSkeletalMeshAsset())
	{
		return Fail(TEXT("no skeletal mesh component with a mesh"));
	}
	if (Positions.Num() != Offsets.Num())
	{
		return Fail(FString::Printf(TEXT("%d positions but %d offsets"), Positions.Num(), Offsets.Num()));
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetNumberField(TEXT("set"), SetId);
	Obj->SetNumberField(TEXT("positions"), Positions.Num());
	if (Positions.Num() == 0)
	{
		Mesh->RemoveExternalMorphSet(0, SetId);
		Mesh->MarkRenderDynamicDataDirty();
		Obj->SetBoolField(TEXT("removed"), true);
		return ToJson(Obj);
	}
	const FSkeletalMeshLODRenderData* LOD = Lod0(Mesh->GetSkeletalMeshAsset());
	if (!LOD)
	{
		return Fail(TEXT("no LOD 0 render data"));
	}
	const int32 NumVerts = static_cast<int32>(LOD->GetNumVertices());
	const float Match2 = FMath::Square(FMath::Max(MatchCm, 1.e-4f));
	// the deltas, one per render vertex (a vertex matched by two positions takes the first), sorted by vertex
	TArray<FMorphTargetDelta> Deltas;
	TArray<bool> Found;
	Found.Init(false, Positions.Num());
	TSet<int32> Sections;
	for (int32 s = 0; s < LOD->RenderSections.Num(); ++s)
	{
		const FSkelMeshRenderSection& Section = LOD->RenderSections[s];
		if (Section.HasClothingData() || Section.bDisabled)
		{
			continue;
		}
		for (uint32 v = Section.BaseVertexIndex; v < Section.BaseVertexIndex + Section.NumVertices; ++v)
		{
			const FVector3f& P = LOD->StaticVertexBuffers.PositionVertexBuffer.VertexPosition(v);
			for (int32 i = 0; i < Positions.Num(); ++i)
			{
				if (FVector3f::DistSquared(P, FVector3f(Positions[i])) <= Match2)
				{
					FMorphTargetDelta& D = Deltas.AddDefaulted_GetRef();
					D.PositionDelta = FVector3f(Offsets[i]);
					D.TangentZDelta = FVector3f::ZeroVector;
					D.SourceIdx = v;
					Found[i] = true;
					Sections.Add(s);
					break;
				}
			}
		}
	}
	TArray<TSharedPtr<FJsonValue>> Unmatched;
	for (int32 i = 0; i < Found.Num(); ++i)
	{
		if (!Found[i])
		{
			Unmatched.Add(MakeShared<FJsonValueNumber>(i));
		}
	}
	Obj->SetNumberField(TEXT("matched"), Positions.Num() - Unmatched.Num());
	Obj->SetArrayField(TEXT("unmatched"), Unmatched);
	Obj->SetNumberField(TEXT("vertices"), Deltas.Num());
	TArray<TSharedPtr<FJsonValue>> SectionJson;
	for (const int32 s : Sections)
	{
		SectionJson.Add(MakeShared<FJsonValueNumber>(s));
	}
	Obj->SetArrayField(TEXT("sections"), SectionJson);
	if (Deltas.Num() == 0)
	{
		return Fail(TEXT("no render vertex at any of the positions"));
	}
	Deltas.Sort([](const FMorphTargetDelta& A, const FMorphTargetDelta& B) { return A.SourceIdx < B.SourceIdx; });

	FMorphTargetLODModel Model;
	Model.Reset();
	Model.Vertices = MoveTemp(Deltas);
	Model.NumVertices = Model.Vertices.Num();
	Model.NumBaseMeshVerts = NumVerts;
	Model.SectionIndices = Sections.Array();

	// the GPU buffers are a render resource: released and freed on the render thread when the component lets go
	TSharedPtr<FExternalMorphSet> Set(new FExternalMorphSet, [](FExternalMorphSet* S)
	{
		ENQUEUE_RENDER_COMMAND(MTReleaseVertexOffsets)([S](FRHICommandListImmediate&)
		{
			S->MorphBuffers.ReleaseResource();
			delete S;
		});
	});
	Set->Name = *FString::Printf(TEXT("MT_VertexOffsets_%d"), SetId);
	Set->MorphBuffers.SetEmptyMorphCPUDataOnInitRHI(false);
	const FMorphTargetLODModel* Models[] = {&Model};
	Set->MorphBuffers.InitMorphResourcesStreaming(GMaxRHIShaderPlatform, LOD->RenderSections, Models, NumVerts, 0.001f);
	if (!Set->MorphBuffers.IsMorphCPUDataValid() || Set->MorphBuffers.GetNumMorphs() == 0)
	{
		return Fail(TEXT("the platform's shaders take no GPU morph targets: nothing was set"));
	}
	if (Set->MorphBuffers.GetNumBatches() == 0)
	{
		// every delta under the compression's precision: initialising the RHI buffers would assert
		// (MorphTargetVertexInfoBuffers.cpp InitRHI)
		return Fail(TEXT("every offset is below the morph compression's precision: nothing was set"));
	}
	// Without the GPU skin cache the morph needs each drawn material compiled for morph targets (the automatic
	// update looks at the mesh's own morphs only, SkinnedMeshComponent.cpp): the materials that are not are named
	TArray<TSharedPtr<FJsonValue>> NoMorphUsage;
	for (const int32 s : Sections)
	{
		const UMaterialInterface* Mi = Mesh->GetMaterial(LOD->RenderSections[s].MaterialIndex);
		const UMaterial* Base = Mi ? Mi->GetMaterial() : nullptr;
		if (Base && !Base->GetUsageByFlag(MATUSAGE_MorphTargets))
		{
			NoMorphUsage.Add(MakeShared<FJsonValueString>(Mi->GetPathName()));
		}
	}
	Obj->SetArrayField(TEXT("materials_not_for_morphs"), NoMorphUsage);
	const IConsoleVariable* SkinCache = IConsoleManager::Get().FindConsoleVariable(TEXT("r.SkinCache.Mode"));
	Obj->SetNumberField(TEXT("skin_cache_mode"), SkinCache ? SkinCache->GetInt() : -1);
	BeginInitResource(&Set->MorphBuffers);
	Mesh->AddExternalMorphSet(0, SetId, Set);
	Mesh->RefreshExternalMorphTargetWeights(false);
	if (!Mesh->IsValidExternalMorphSetLODIndex(0))
	{
		return Fail(TEXT("the component has no LOD 0 external morph data"));
	}
	FExternalMorphWeightData& Weights = Mesh->GetExternalMorphWeights(0);
	FExternalMorphSetWeights* Mine = Weights.MorphSets.Find(SetId);
	if (!Mine || Mine->Weights.Num() != 1)
	{
		return Fail(TEXT("the morph set registered no weight"));
	}
	Mine->Weights[0] = 1.f;
	Mine->UpdateNumActiveMorphTargets();
	Weights.UpdateNumActiveMorphTargets();
	Mesh->MarkRenderDynamicDataDirty();
	Obj->SetNumberField(TEXT("weight"), Mine->Weights[0]);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::SetVertexOffsetWeights(USkeletalMeshComponent* Mesh, const TArray<int32>& SetIds,
                                                   const TArray<float>& Weights)
{
	if (!Mesh || !Mesh->GetSkeletalMeshAsset())
	{
		return Fail(TEXT("no skeletal mesh component with a mesh"));
	}
	if (SetIds.Num() != Weights.Num())
	{
		return Fail(FString::Printf(TEXT("%d set ids but %d weights"), SetIds.Num(), Weights.Num()));
	}
	if (!Mesh->IsValidExternalMorphSetLODIndex(0))
	{
		return Fail(TEXT("the component has no LOD 0 external morph data"));
	}
	FExternalMorphWeightData& Data = Mesh->GetExternalMorphWeights(0);
	// every id and weight checked before any weight changes: a refused call sets nothing
	TSet<int32> Seen;
	for (int32 i = 0; i < SetIds.Num(); ++i)
	{
		const FExternalMorphSetWeights* Set = Data.MorphSets.Find(SetIds[i]);
		if (!Set || Set->Weights.Num() != 1)
		{
			return Fail(FString::Printf(TEXT("no vertex offset set %d on the component"), SetIds[i]));
		}
		bool bAlready = false;
		Seen.Add(SetIds[i], &bAlready);
		if (bAlready)
		{
			return Fail(FString::Printf(TEXT("set %d given twice"), SetIds[i]));
		}
		if (!FMath::IsFinite(Weights[i]))
		{
			return Fail(FString::Printf(TEXT("set %d: the weight is not a finite number"), SetIds[i]));
		}
	}
	TArray<TSharedPtr<FJsonValue>> Got;
	for (int32 i = 0; i < SetIds.Num(); ++i)
	{
		FExternalMorphSetWeights* Set = Data.MorphSets.Find(SetIds[i]);
		Set->Weights[0] = FMath::Clamp(Weights[i], 0.f, 1.f);
		Set->UpdateNumActiveMorphTargets();
		Got.Add(MakeShared<FJsonValueNumber>(Set->Weights[0]));
	}
	Data.UpdateNumActiveMorphTargets();
	Mesh->MarkRenderDynamicDataDirty();
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetNumberField(TEXT("sets"), SetIds.Num());
	Obj->SetArrayField(TEXT("weights"), Got);
	return ToJson(Obj);
}
