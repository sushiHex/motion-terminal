// UHeroDynamicsTools::SetClothParticleOffsets / ClothParticleOffsetsStatus: chosen cloth particles' animation targets
// driven as if their rest positions were moved, through the running Chaos cloth solver's pre-solve event, no asset
// edited. Why not an edit of the clothing asset's physics mesh: the render cloth is re-embedded on the physics mesh at
// every rebuild of the skeletal mesh (SkeletalMeshBuilder.cpp FinalizeContext -> RestoreClothingFromBackup ->
// UClothingAssetCommon::BindToSkeletalMesh -> GenerateMeshToMeshVertData), so a moved physics mesh under an unmoved
// render mesh detaches the drawn cloth from the simulation at the next rebuild or cook.
#include "HeroDynamicsTools.h"

#include "ChaosCloth/ChaosClothingSimulation.h"
#include "ChaosCloth/ChaosClothingSimulationCloth.h"
#include "ChaosCloth/ChaosClothingSimulationInteractor.h"
#include "ChaosCloth/ChaosClothingSimulationSkeletalMesh.h"
#include "ChaosCloth/ChaosClothingSimulationSolver.h"
#include "Chaos/PBDSoftsSolverParticles.h"           // Softs::FPAndInvM
#include "ClothingAsset.h"
#include "ClothingSimulationInstance.h"
#include "ClothVertBoneData.h"
#include "GPUSkinPublicDefs.h"                       // MAX_TOTAL_INFLUENCES
#include "Components/SkeletalMeshComponent.h"
#include "Engine/SkeletalMesh.h"
#include "HeroToolJson.h"
#include "Rendering/SkeletalMeshLODRenderData.h"
#include "Rendering/SkeletalMeshRenderData.h"

using HeroToolJson::Fail;
using HeroToolJson::ToJson;

PRAGMA_DISABLE_DEPRECATION_WARNINGS  // Chaos::FClothingSimulation and its solver API: deprecated in 5.7, still what the engine runs

namespace HeroParticleOffsets
{
	using Chaos::Softs::FSolverVec3;

	/** One component's offsets and what its callback has done (written on the cloth task, read with it idle). */
	struct FParticleOffsetState
	{
		const UClothingAssetCommon* Asset = nullptr;   // compared, never dereferenced off the game thread
		int32 NumPoints = 0;                           // the asset's LOD 0 particles
		TArray<int32> Particles;
		TArray<FVector3f> Offsets;                     // reference pose, component space
		TArray<FVector3f> Axes;                        // unit axis of each rest normal's turn
		TArray<float> Angles;                          // radians
		TArray<FSolverVec3> Scratch;                   // the last applied offsets, solver space
		TMap<int32, FSolverVec3> Carried;              // offsets the previous targets already hold (a replaced set's)
		bool bFresh = true;                            // the previous targets do not hold this set's offsets yet
		int64 Steps = 0, Applied = 0, SkippedLod = 0, SkippedMismatch = 0, Fresh = 0, Resets = 0;
		float MaxAppliedCm = 0.f;
	};

	struct FParticleOffsetEntry
	{
		Chaos::FClothingSimulationSolver* Solver = nullptr;   // compared only: a dead solver took its delegates along
		FDelegateHandle Handle;
		TSharedPtr<FParticleOffsetState> State;
		TWeakObjectPtr<UClothingAssetCommon> Asset;
		FString AssetName;
	};

	/** Game thread only. */
	TMap<TWeakObjectPtr<USkeletalMeshComponent>, FParticleOffsetEntry> ParticleOffsetEntries;

	UClothingAssetCommon* FindAsset(USkeletalMeshComponent* Mesh, const FString& Name, int32& OutIndex)
	{
		USkeletalMesh* Skel = Mesh ? Mesh->GetSkeletalMeshAsset() : nullptr;
		if (!Skel)
		{
			return nullptr;
		}
		const TArray<TObjectPtr<UClothingAssetBase>>& Assets = Skel->GetMeshClothingAssets();
		for (int32 i = 0; i < Assets.Num(); ++i)
		{
			UClothingAssetCommon* A = Cast<UClothingAssetCommon>(Assets[i]);
			if (A && A->GetName() == Name && A->LodData.Num() > 0)
			{
				OutIndex = i;
				return A;
			}
		}
		return nullptr;
	}

	/** The Chaos solver running `Asset` on this component, or null (no simulation yet, or not a Chaos one). */
	Chaos::FClothingSimulationSolver* FindSolver(USkeletalMeshComponent* Mesh, const UClothingAssetCommon* Asset)
	{
		if (!Mesh || !Asset)
		{
			return nullptr;
		}
		for (FClothingSimulationInstance& Instance : Mesh->GetClothingSimulationInstances())
		{
			IClothingSimulationInterface* Base = Instance.GetClothingSimulation();
			// the engine's own interactor makes this cast (ChaosClothingSimulationInteractor.cpp Sync)
			if (!Base || !Cast<UChaosClothingSimulationInteractor>(Instance.GetClothingSimulationInteractor()))
			{
				continue;
			}
			Chaos::FClothingSimulationSolver* Solver = static_cast<Chaos::FClothingSimulation*>(Base)->GetSolver();
			if (!Solver)
			{
				continue;
			}
			for (const Chaos::FClothingSimulationCloth* Cloth : Solver->GetCloths())
			{
				// FClothingSimulation only ever makes skeletal-mesh adapters (ChaosClothingSimulation.cpp CreateActor)
				const Chaos::FClothingSimulationSkeletalMesh* Skel = Cloth
					? static_cast<const Chaos::FClothingSimulationSkeletalMesh*>(Cloth->GetMesh()) : nullptr;
				if (Skel && Skel->GetAsset() == Asset)
				{
					return Solver;
				}
			}
		}
		return nullptr;
	}

	/** Removes an entry's callback when the component still runs the solver it was set on (found through the asset
	    object, not its name); drops the entry either way. Cloth task idle. */
	void RemoveEntry(const TWeakObjectPtr<USkeletalMeshComponent>& Key)
	{
		FParticleOffsetEntry* Entry = ParticleOffsetEntries.Find(Key);
		if (!Entry)
		{
			return;
		}
		USkeletalMeshComponent* Mesh = Key.Get();
		if (Mesh && Entry->Solver && FindSolver(Mesh, Entry->Asset.Get()) == Entry->Solver)
		{
			// a simulation recreated at the same address has no delegate with this handle: removing it does nothing
			Entry->Solver->RemovePreAdvanceCallback(Entry->Handle);
		}
		ParticleOffsetEntries.Remove(Key);
	}

	void PruneDead()
	{
		for (auto It = ParticleOffsetEntries.CreateIterator(); It; ++It)
		{
			if (!It.Key().IsValid())
			{
				It.RemoveCurrent();              // the component and its simulation, delegates included, are gone
			}
		}
	}

	/** The pre-solve step, on the cloth task: after the cloth's skinning made its animation targets and
	    ApplyPreSimulationTransforms computed their velocities from them (ChaosClothingSimulationSolver.cpp
	    UpdateCloths, 2177-2188), before the step interpolates the kinematic targets and centres the max distances. */
	void ApplyOffsets(Chaos::FClothingSimulationSolver* Solver, FParticleOffsetState& S, float Dt)
	{
		++S.Steps;
		for (const Chaos::FClothingSimulationCloth* Cloth : Solver->GetCloths())
		{
			const Chaos::FClothingSimulationSkeletalMesh* Skel = Cloth
				? static_cast<const Chaos::FClothingSimulationSkeletalMesh*>(Cloth->GetMesh()) : nullptr;
			if (!Skel || Skel->GetAsset() != S.Asset)
			{
				continue;
			}
			// the mesh's own interface, called through the base: FClothingSimulationSkeletalMesh is final and its overrides
			// are not exported (a call through the derived type is devirtualised and does not link)
			const Chaos::FClothingSimulationMesh* Mesh = Cloth->GetMesh();
			if (Cloth->GetLODIndex(Solver) != 0)
			{
				++S.SkippedLod;
				S.bFresh = true;                 // back on LOD 0 its previous targets are wrapped from another LOD
				S.Carried.Reset();
				return;
			}
			const int32 Range = Cloth->GetParticleRangeId(Solver);
			if (Range == INDEX_NONE || Cloth->GetNumParticles(Solver) != S.NumPoints ||
			    Mesh->GetNumPoints(0) != S.NumPoints)
			{
				++S.SkippedMismatch;
				S.bFresh = true;
				S.Carried.Reset();
				return;
			}
			const TConstArrayView<FClothVertBoneData> BoneData = Mesh->GetBoneData(0);
			const TConstArrayView<FVector3f> RestNormals = Mesh->GetNormals(0);
			const TConstArrayView<int32> BoneMap = Mesh->GetBoneMap();
			const TArray<FMatrix44f>& RefToLocal = Mesh->GetRefToLocalMatrices();
			// component space to the solver's, exactly as the skinning makes the targets
			// (ChaosClothingSimulationAccessoryMesh.cpp SkinPhysicsMesh 94-100: translation and scale, no rotation)
			FTransform ToLocalReal = Mesh->GetComponentToWorldTransform();
			ToLocalReal.AddToTranslation(-Solver->GetLocalSpaceLocation());
			const Chaos::FReal Scale = Solver->GetLocalSpaceScale();
			const Chaos::FReal ScaleInv = Scale > UE_SMALL_NUMBER ? 1. / Scale : 1.;
			ToLocalReal.MultiplyScale3D(FVector(ScaleInv));
			ToLocalReal.ScaleTranslation(ScaleInv);
			const FTransform3f ToLocal(ToLocalReal);

			TArrayView<FSolverVec3> Anim = Solver->GetAnimationPositionsView(Range);
			TArrayView<FSolverVec3> Old = Solver->GetOldAnimationPositionsView(Range);
			TArrayView<FSolverVec3> AnimNormals = Solver->GetAnimationNormalsView(Range);
			TArrayView<FSolverVec3> OldNormals = Solver->GetOldAnimationNormalsView(Range);
			TArrayView<FSolverVec3> AnimVel = Solver->GetAnimationVelocitiesView(Range);
			TArrayView<FSolverVec3> X = Solver->GetParticleXsView(Range);
			TArrayView<FSolverVec3> V = Solver->GetParticleVsView(Range);
			TArrayView<Chaos::Softs::FPAndInvM> PInvM = Solver->GetParticlePandInvMsView(Range);
			const int32 M = S.Particles.Num();
			TArray<FSolverVec3> Offset;
			TArray<FVector3f> Normals;
			Offset.SetNum(M);
			Normals.SetNum(M);
			// whether the solver reset this step: ResetStartPose (ChaosClothingSimulationSolver.cpp 644-663) sets every
			// particle and its previous target to the raw target with velocity 0, and ApplyPreSimulationTransforms
			// (1871-1878) then moves particle and previous target by the same transform: both still equal, velocity
			// still 0. On any other step a free (simulated) particle is neither on its previous target nor at rest. A
			// set of held particles alone cannot tell (a held one sits on its previous target every step): no reset is
			// read then, and a reset costs one step of target sweep.
			bool bReset = M > 0, bAnyFree = false;
			for (int32 i = 0; i < M; ++i)
			{
				const int32 P = S.Particles[i];
				if (!BoneData.IsValidIndex(P) || !RestNormals.IsValidIndex(P) || !Anim.IsValidIndex(P) ||
				    !V.IsValidIndex(P) || !X.IsValidIndex(P) || !PInvM.IsValidIndex(P))
				{
					++S.SkippedMismatch;
					return;
				}
				const FClothVertBoneData& B = BoneData[P];
				const FVector3f RestN = S.Angles[i] != 0.f
					? FQuat4f(S.Axes[i], S.Angles[i]).RotateVector(RestNormals[P]) : RestNormals[P];
				FVector3f D(ForceInitToZero), N(ForceInitToZero);
				for (int32 k = 0; k < B.NumInfluences && k < MAX_TOTAL_INFLUENCES; ++k)
				{
					const int32 Used = B.BoneIndices[k];
					if (!BoneMap.IsValidIndex(Used) || !RefToLocal.IsValidIndex(BoneMap[Used]))
					{
						continue;
					}
					const FMatrix44f& Bone = RefToLocal[BoneMap[Used]];
					D += Bone.TransformVector(S.Offsets[i]) * B.BoneWeights[k];
					N += Bone.TransformVector(RestN) * B.BoneWeights[k];
				}
				Offset[i] = FSolverVec3(ToLocal.TransformVector(D));
				Normals[i] = ToLocal.TransformVector(N).GetSafeNormal();
				bAnyFree |= PInvM[P].InvM > 0.f;
				bReset &= V[P].X == 0.f && V[P].Y == 0.f && V[P].Z == 0.f && X[P] == Old[P];
			}
			bReset &= bAnyFree;
			S.Fresh += S.bFresh ? 1 : 0;
			S.Resets += bReset ? 1 : 0;
			for (int32 i = 0; i < M; ++i)
			{
				const int32 P = S.Particles[i];
				const FSolverVec3& O = Offset[i];
				Anim[P] += O;
				AnimNormals[P] = FSolverVec3(Normals[i]);
				if (bReset)
				{
					// the solver started everything at the raw targets: start it at the offset ones
					Old[P] += O;
					X[P] += O;
					PInvM[P].P += O;
					OldNormals[P] = AnimNormals[P];
				}
				else if (S.bFresh)
				{
					// the previous targets hold none of this set's offsets (or a replaced set's): no sweep of the target
					// from where it was to where it goes
					const FSolverVec3* Before = S.Carried.Find(P);
					Old[P] += Before ? FSolverVec3(O - *Before) : O;
					OldNormals[P] = AnimNormals[P];
				}
				if (Dt > 0.f)
				{
					// what ApplyPreSimulationTransforms computed (1881), from the offset targets; its relative velocity
					// clamp (1884, p.ChaosCloth.Solver.MaxVelocity) is off by default and not redone
					AnimVel[P] = (Anim[P] - Old[P]) / Dt;
				}
				S.MaxAppliedCm = FMath::Max(S.MaxAppliedCm, (float)(O.Length() * Scale));
			}
			S.Scratch = MoveTemp(Offset);
			S.Carried.Reset();
			S.bFresh = false;
			++S.Applied;
			return;
		}
		++S.SkippedMismatch;
	}
}

void UHeroDynamicsTools::RemoveAllClothParticleOffsets()
{
	using namespace HeroParticleOffsets;
	TArray<TWeakObjectPtr<USkeletalMeshComponent>> Keys;
	ParticleOffsetEntries.GetKeys(Keys);
	for (const TWeakObjectPtr<USkeletalMeshComponent>& Key : Keys)
	{
		if (USkeletalMeshComponent* Mesh = Key.Get())
		{
			Mesh->WaitForExistingParallelClothSimulation_GameThread();
		}
		RemoveEntry(Key);
	}
	ParticleOffsetEntries.Empty();
}

FString UHeroDynamicsTools::SetClothParticleOffsets(USkeletalMeshComponent* Mesh, const FString& AssetName,
                                                    const TArray<int32>& Particles, const TArray<FVector>& Offsets,
                                                    const TArray<FVector>& Rotations)
{
	using namespace HeroParticleOffsets;
	if (!Mesh || !Mesh->GetSkeletalMeshAsset())
	{
		return Fail(TEXT("no skeletal mesh component with a mesh"));
	}
	if (Particles.Num() != Offsets.Num() || Particles.Num() != Rotations.Num())
	{
		return Fail(FString::Printf(TEXT("%d particles, %d offsets, %d rotations: one each"), Particles.Num(),
		                            Offsets.Num(), Rotations.Num()));
	}
	// the cloth task idle while the solver's events change (FPhysicsSolverEvents: "Events are not threadsafe")
	Mesh->WaitForExistingParallelClothSimulation_GameThread();
	PruneDead();
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetStringField(TEXT("asset"), AssetName);
	Obj->SetNumberField(TEXT("particles"), Particles.Num());
	if (Particles.Num() == 0)
	{
		// the previous targets keep the removed offsets for one step: a one-step pull back to the raw ones
		RemoveEntry(Mesh);
		Obj->SetBoolField(TEXT("removed"), true);
		return ToJson(Obj);
	}
	int32 AssetIndex = INDEX_NONE;
	UClothingAssetCommon* Asset = FindAsset(Mesh, AssetName, AssetIndex);
	if (!Asset)
	{
		return Fail(FString::Printf(TEXT("no clothing asset %s with a LOD 0 on this mesh"), *AssetName));
	}
	const int32 N = Asset->LodData[0].PhysicalMeshData.Vertices.Num();
	TSet<int32> Moved;
	float MaxOffset = 0.f;
	for (int32 i = 0; i < Particles.Num(); ++i)
	{
		if (Particles[i] < 0 || Particles[i] >= N || Moved.Contains(Particles[i]) || Offsets[i].ContainsNaN() ||
		    Rotations[i].ContainsNaN())
		{
			return Fail(FString::Printf(TEXT("particle %d: a distinct index under %d with finite offset and rotation"),
			                            Particles[i], N));
		}
		Moved.Add(Particles[i]);
		MaxOffset = FMath::Max(MaxOffset, (float)Offsets[i].Length());
	}
	// every LOD 0 render vertex the moved particles carry must be drawn from the simulation alone, as the skin cache
	// draws it (GpuSkinCacheComputeShader.usf 277-357): the cloth weight (each influence under 0xFFFF adds
	// 1 - its contribution, divided by the influence count, times the component's ClothBlendWeight) at 1 and its
	// influences' weights summing over 1e-4, else part of it stays on its own skin and tears from the rest
	if (Mesh->ClothBlendWeight < 1.f)
	{
		return Fail(FString::Printf(TEXT("the component's cloth blend weight is %.3f: the drawn cloth is part skin, "
		                                 "the offsets would not show where the simulation puts them"),
		                            Mesh->ClothBlendWeight));
	}
	const FSkeletalMeshRenderData* RenderData = Mesh->GetSkeletalMeshRenderData();
	if (!RenderData || RenderData->LODRenderData.Num() == 0)
	{
		return Fail(TEXT("no LOD 0 render data"));
	}
	const FSkeletalMeshLODRenderData& LOD = RenderData->LODRenderData[0];
	int32 Vertices = 0, Carried = 0, StaticShare = 0, Pinned = 0;
	float LeastWeight = 1.f;
	for (const FSkelMeshRenderSection& Section : LOD.RenderSections)
	{
		if (!Section.HasClothingData() || Section.CorrespondClothAssetIndex != AssetIndex ||
		    Section.ClothMappingDataLODs.Num() == 0 || Section.NumVertices == 0)
		{
			continue;
		}
		if (Section.ClothingData.AssetLodIndex != 0)
		{
			return Fail(FString::Printf(TEXT("render LOD 0 draws %s from its cloth LOD %d, not the LOD 0 particles "
			                                 "offset"), *AssetName, Section.ClothingData.AssetLodIndex));
		}
		const TArray<FMeshToMeshVertData>& Map = Section.ClothMappingDataLODs[0];
		const int32 NumVerts = (int32)Section.NumVertices;
		if (Map.Num() % NumVerts != 0)
		{
			return Fail(TEXT("a cloth section's mapping is not a whole number of influences per vertex"));
		}
		const int32 K = Map.Num() / NumVerts;
		for (int32 v = 0; v < NumVerts; ++v)
		{
			++Vertices;
			bool bCarried = false;
			float Weight = 0.f, SumWeights = 0.f;
			int32 Used = 0;
			for (int32 k = 0; k < K; ++k)
			{
				const FMeshToMeshVertData& D = Map[v * K + k];
				if (D.SourceMeshVertIndices[3] >= 0xFFFF)
				{
					continue;
				}
				++Used;
				Weight += 1.f - D.SourceMeshVertIndices[3] / 65535.f;
				SumWeights += K > 1 ? D.Weight : 1.f;
				for (int32 c = 0; c < 3; ++c)
				{
					bCarried |= Moved.Contains(D.SourceMeshVertIndices[c]);
				}
			}
			Weight = K > 1 ? Weight / K : Weight;
			Weight = SumWeights > 1.e-4f ? Weight : 0.f;
			Pinned += Used == 0 ? 1 : 0;
			if (bCarried)
			{
				++Carried;
				LeastWeight = FMath::Min(LeastWeight, Weight);
				StaticShare += Weight < 1.f - 1.e-4f ? 1 : 0;
			}
		}
	}
	Obj->SetNumberField(TEXT("render_vertices"), Vertices);
	Obj->SetNumberField(TEXT("render_carried"), Carried);
	Obj->SetNumberField(TEXT("render_static_share"), StaticShare);
	Obj->SetNumberField(TEXT("render_pinned"), Pinned);
	Obj->SetNumberField(TEXT("render_least_cloth_weight"), LeastWeight);
	Obj->SetNumberField(TEXT("max_offset_cm"), MaxOffset);
	if (Vertices == 0)
	{
		return Fail(FString::Printf(TEXT("no LOD 0 render section draws %s"), *AssetName));
	}
	if (StaticShare > 0)
	{
		return Fail(FString::Printf(TEXT("%d of the %d render vertices the offset particles carry keep part of their own "
		                                 "skin (least cloth weight %.4f): they would not follow, nothing was set"),
		                            StaticShare, Carried, LeastWeight));
	}
	Chaos::FClothingSimulationSolver* Solver = FindSolver(Mesh, Asset);
	if (!Solver)
	{
		return Fail(FString::Printf(TEXT("no running Chaos cloth simulation of %s on this component"), *AssetName));
	}
	TSharedPtr<FParticleOffsetState> State = MakeShared<FParticleOffsetState>();
	State->Asset = Asset;
	State->NumPoints = N;
	State->Particles = Particles;
	for (int32 i = 0; i < Particles.Num(); ++i)
	{
		State->Offsets.Add(FVector3f(Offsets[i]));
		const float Angle = (float)Rotations[i].Length();
		State->Angles.Add(Angle);
		State->Axes.Add(Angle > 1.e-8f ? FVector3f(Rotations[i] / Angle) : FVector3f::XAxisVector);
	}
	// everything checked: replace the component's set, the previous targets' offsets carried so the new set's first
	// step neither adds its offsets twice nor sweeps them in
	// (in last step's solver frame: under a group rotation since, a small residual for one step)
	if (const FParticleOffsetEntry* Prev = ParticleOffsetEntries.Find(Mesh))
	{
		if (Prev->Solver == Solver && Prev->State && Prev->State->Asset == Asset)
		{
			if (Prev->State->Applied > 0 && !Prev->State->bFresh)
			{
				for (int32 i = 0; i < Prev->State->Particles.Num() && i < Prev->State->Scratch.Num(); ++i)
				{
					State->Carried.Add(Prev->State->Particles[i], Prev->State->Scratch[i]);
				}
			}
			else
			{
				State->Carried = Prev->State->Carried;     // replaced before it ran: what it would have carried
			}
		}
	}
	RemoveEntry(Mesh);
	FParticleOffsetEntry Entry;
	Entry.Solver = Solver;
	Entry.State = State;
	Entry.Asset = Asset;
	Entry.AssetName = AssetName;
	Entry.Handle = Solver->AddPreAdvanceCallback(FSolverPreAdvance::FDelegate::CreateLambda(
		[Solver, State](Chaos::FReal Dt) { ApplyOffsets(Solver, *State, (float)Dt); }));
	ParticleOffsetEntries.Add(Mesh, MoveTemp(Entry));
	return ToJson(Obj);
}

FString UHeroDynamicsTools::ClothParticleOffsetsStatus(USkeletalMeshComponent* Mesh)
{
	using namespace HeroParticleOffsets;
	if (!Mesh)
	{
		return Fail(TEXT("no component"));
	}
	Mesh->WaitForExistingParallelClothSimulation_GameThread();
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	const FParticleOffsetEntry* Entry = ParticleOffsetEntries.Find(Mesh);
	Obj->SetBoolField(TEXT("registered"), Entry != nullptr);
	Obj->SetNumberField(TEXT("cloth_blend_weight"), Mesh->ClothBlendWeight);
	if (!Entry)
	{
		return ToJson(Obj);
	}
	const FParticleOffsetState& S = *Entry->State;
	Obj->SetStringField(TEXT("asset"), Entry->AssetName);
	Obj->SetBoolField(TEXT("solver_same"), Entry->Asset.IsValid() && FindSolver(Mesh, Entry->Asset.Get()) == Entry->Solver);
	Obj->SetNumberField(TEXT("steps"), (double)S.Steps);
	Obj->SetNumberField(TEXT("applied"), (double)S.Applied);
	Obj->SetNumberField(TEXT("skipped_lod"), (double)S.SkippedLod);
	Obj->SetNumberField(TEXT("skipped_mismatch"), (double)S.SkippedMismatch);
	Obj->SetNumberField(TEXT("fresh"), (double)S.Fresh);
	Obj->SetNumberField(TEXT("resets"), (double)S.Resets);
	Obj->SetNumberField(TEXT("max_applied_cm"), S.MaxAppliedCm);
	return ToJson(Obj);
}

PRAGMA_ENABLE_DEPRECATION_WARNINGS
