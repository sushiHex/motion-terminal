// UHeroDynamicsTools::SetClothSurfaceRide / SetClothSurfaceRideLimit / ClothSurfaceRideStatus: a clothing asset's
// animation targets kept out of the cloth collision bodies (a held one: beyond the overlap the art has with that body at
// the reference pose), through the running Chaos cloth solver's pre-solve event. Why the targets: a held (kinematic)
// particle is skipped by collision (PerParticlePBDCollisionConstraint.cpp 171) and set to its interpolated target every
// substep (ChaosClothingSimulationSolver.cpp 234-251), so a held row inside a lifted thigh stays there; a free particle's
// max distance, backstop and anim drive are centred on its target (ChaosClothConstraints.cpp 1010, 1043-1044, 1087), and
// collision needs it a thickness out (PerParticlePBDCollisionConstraint.cpp 190): a target inside a body leaves the two
// fighting, so every free target is kept a thickness out.
// The bodies are the collision physics asset's own, posed each step by the cloth mesh's bone transforms (the pose the
// solver's colliders are built from, ChaosClothingSimulationCollider.cpp 945-959), one per element, so each held
// particle's allowance belongs to one body. Depth as FTaperedCapsule::PhiWithNormal measures it (TaperedCapsule.h
// 113-121: the clamped axis point, the radius interpolated there, the radial normal), the engine's default tapered
// capsule (p.ChaosCloth.UseOptimizedTaperedCapsule, ChaosClothingSimulationCollider.cpp 35).
// The work is done in component space (the bones' space): the targets are taken there and the offsets sent back, so a
// teleport or the solver's local space moving does not move a held row's limited offset.
// The callback runs once per solver update, before its substeps (ChaosClothingSimulationSolver.cpp 2188, 2256); an
// update of zero time (a LOD switch, ChaosClothingSimulation.cpp 759) applies the last offsets and advances nothing.
#include "HeroDynamicsTools.h"

#include "ChaosCloth/ChaosClothingSimulation.h"
#include "ChaosCloth/ChaosClothingSimulationCloth.h"
#include "ChaosCloth/ChaosClothingSimulationInteractor.h"
#include "ChaosCloth/ChaosClothingSimulationSkeletalMesh.h"
#include "ChaosCloth/ChaosClothingSimulationSolver.h"
#include "ChaosCloth/ChaosClothConfig.h"
#include "Chaos/PBDSoftsSolverParticles.h"           // Softs::FPAndInvM
#include "ClothingAsset.h"
#include "ClothingSimulationInstance.h"
#include "Components/SkeletalMeshComponent.h"
#include "Engine/SkeletalMesh.h"
#include "HAL/PlatformTime.h"
#include "HeroToolJson.h"
#include "PhysicsEngine/PhysicsAsset.h"
#include "PhysicsEngine/SkeletalBodySetup.h"

using HeroToolJson::Fail;
using HeroToolJson::ToJson;

PRAGMA_DISABLE_DEPRECATION_WARNINGS  // Chaos::FClothingSimulation and its solver API: deprecated in 5.7, still what the engine runs

namespace HeroSurfaceRide
{
	using Chaos::Softs::FSolverVec3;
	using Chaos::Softs::FSolverReal;

	/** One element of the collision physics asset: a tapered capsule (a sphere: equal ends) in its bone's frame. */
	struct FBody
	{
		int32 Bone = INDEX_NONE;            // the mesh's reference skeleton index (the cloth mesh's bone transforms)
		FVector3f A, B;                     // bone frame; radius Ra at A, Rb at B
		float Ra = 0.f, Rb = 0.f;
	};

	/** Signed depth (positive inside) of X in a tapered capsule, and its outward normal, as FTaperedCapsule::
	    PhiWithNormal measures it (TaperedCapsule.h 113-121). On the axis the normal is zero (no direction to push). */
	float CapsuleDepth(const FVector3f& X, const FVector3f& A, float Ra, const FVector3f& B, float Rb, FVector3f& OutN)
	{
		const FVector3f Ab = B - A;
		const float Len = Ab.Size();
		const FVector3f Axis = Len > UE_SMALL_NUMBER ? Ab / Len : FVector3f::ZeroVector;
		const float T = Len > UE_SMALL_NUMBER ? FMath::Clamp(FVector3f::DotProduct(X - A, Axis), 0.f, Len) : 0.f;
		const float R = Len > UE_SMALL_NUMBER ? FMath::Lerp(Ra, Rb, T / Len) : FMath::Max(Ra, Rb);
		const FVector3f D = X - (A + Axis * T);
		const float Dist = D.Size();
		OutN = Dist > UE_SMALL_NUMBER ? D / Dist : FVector3f::ZeroVector;
		return R - Dist;
	}

	/** The bodies posed in component space for one step: ends, radii and a bounding sphere each (cm). */
	struct FPosed
	{
		TArray<FVector3f, TInlineAllocator<64>> PA, PB, BoundC;
		TArray<float, TInlineAllocator<64>> RA, RB, BoundR;
		void Pose(const TArray<FBody>& Bodies, TFunctionRef<FTransform(int32)> BoneOf)
		{
			const int32 NB = Bodies.Num();
			PA.SetNum(NB); PB.SetNum(NB); RA.SetNum(NB); RB.SetNum(NB); BoundC.SetNum(NB); BoundR.SetNum(NB);
			for (int32 b = 0; b < NB; ++b)
			{
				const FTransform T = BoneOf(b);
				PA[b] = FVector3f(T.TransformPosition(FVector(Bodies[b].A)));
				PB[b] = FVector3f(T.TransformPosition(FVector(Bodies[b].B)));
				RA[b] = Bodies[b].Ra;
				RB[b] = Bodies[b].Rb;
				BoundC[b] = (PA[b] + PB[b]) * 0.5f;
				BoundR[b] = (PA[b] - PB[b]).Size() * 0.5f + FMath::Max(RA[b], RB[b]);
			}
		}
	};

	/** One asset's allowances and what its callback has done (written on the cloth task, read with it idle). */
	struct FRideState
	{
		const UClothingAssetCommon* Asset = nullptr;   // compared, never dereferenced off the game thread
		int32 NumPoints = 0;
		float ThicknessCm = 0.f;
		TArray<FBody> Bodies;
		// per particle, the bodies it overlaps at the reference pose deeper than -thickness and that depth (a held
		// particle's allowance for that body; any other body, and a free particle: -thickness)
		TArray<int32> OverlapStart;                    // NumPoints + 1 offsets into the two arrays below
		TArray<int32> OverlapBody;
		TArray<float> OverlapCm;
		bool bFresh = true;                            // the previous targets hold none of this callback's pushes
		int64 Steps = 0, Applied = 0, SkippedLod = 0, SkippedMismatch = 0, ZeroSteps = 0, Resets = 0;
		int32 PushedLast = 0, PushedHeldLast = 0;
		float MaxPushCm = 0.f, MaxHeldPushCm = 0.f, MaxFreePushCm = 0.f;
		double SumUs = 0., MaxUs = 0.;
		TArray<FVector3f> LastOffset;                  // per particle, the offset applied last step (component space)

		// the held-row limit (SetClothSurfaceRideLimit, off unless set): per held particle its offset from its raw
		// target and that offset's velocity (component space, cm and cm/s); the last step's raw targets and the bodies'
		// bone transforms for the one-step prediction
		bool bLimit = false, bAnticipate = false;
		float SpeedCmS = 0.f, AccelCmS2 = 0.f, FloorCm = 0.f;
		bool bHistory = false;
		TArray<FVector3f> HeldV, PrevRaw;
		TArray<FTransform> PrevBones;                  // per body
		int64 LimitedSteps = 0, LimitRestarts = 0;
		// peaks since the last ResetPeaks (the review resets them on its first output frame): what the held rows did
		float PeakLagCm = 0.f, PeakFloorPushCm = 0.f, PeakHeldInCm = -1.e6f, PeakHeldAccelCmS2 = 0.f;
		float PeakHeldStepCm = 0.f;

		// whether the free (simulated) particles' targets are pushed too (SetClothSurfaceRideFree; default true, as
		// before): false rides the held rows only, the free targets left where the skin puts them
		bool bPushFree = true;
		// peaks since the last ResetPeaks, over the pushes applied: the largest step-to-step turn (deg) and change (cm)
		// of a particle's total offset (both over 1 cm, component space; the sum over bodies, not one body's normal),
		// and how many turned past 90 deg
		float PeakTurnDeg = 0.f, PeakPushChangeCm = 0.f;
		int64 Flips = 0;
	};

	struct FRideEntry
	{
		Chaos::FClothingSimulationSolver* Solver = nullptr;   // compared only
		FDelegateHandle Handle;
		TSharedPtr<FRideState> State;
		TWeakObjectPtr<UClothingAssetCommon> Asset;
		FString AssetName;
	};

	/** Game thread only: per component, one entry per asset. */
	TMap<TWeakObjectPtr<USkeletalMeshComponent>, TArray<FRideEntry>> Rides;

	/** The physics asset's spheres, capsules and tapered capsules in their bones' frames, as the cloth collision source
	    takes them (SkeletalMeshComponentPhysics.cpp 204-262: a capsule's +Z end radius 0, -Z end radius 1). */
	TArray<FBody> BodiesOf(const USkeletalMesh* Skel, const UPhysicsAsset* Phys)
	{
		TArray<FBody> Out;
		const FReferenceSkeleton& Ref = Skel->GetRefSkeleton();
		for (const USkeletalBodySetup* Setup : Phys->SkeletalBodySetups)
		{
			const int32 Bone = Setup ? Ref.FindBoneIndex(Setup->BoneName) : INDEX_NONE;
			if (Bone == INDEX_NONE)
			{
				continue;
			}
			for (const FKSphereElem& S : Setup->AggGeom.SphereElems)
			{
				const FVector3f C(S.Center);
				Out.Add({Bone, C, C, S.Radius, S.Radius});
			}
			for (const FKSphylElem& S : Setup->AggGeom.SphylElems)
			{
				const FVector H = S.Rotation.RotateVector(FVector::UpVector) * (S.Length * 0.5f);
				Out.Add({Bone, FVector3f(S.Center - H), FVector3f(S.Center + H), S.Radius, S.Radius});
			}
			for (const FKTaperedCapsuleElem& S : Setup->AggGeom.TaperedCapsuleElems)
			{
				const FVector H = S.Rotation.RotateVector(FVector::UpVector) * (S.Length * 0.5f);
				Out.Add({Bone, FVector3f(S.Center + H), FVector3f(S.Center - H), S.Radius0, S.Radius1});
			}
		}
		return Out;
	}

	/** Particle P's allowance in body b (cm): its reference-pose overlap if held and it overlaps, else -thickness. */
	float AllowanceOf(const FRideState& S, int32 P, int32 b, bool bHeld)
	{
		float Allow = -S.ThicknessCm;
		if (bHeld)
		{
			for (int32 o = S.OverlapStart[P]; o < S.OverlapStart[P + 1]; ++o)
			{
				Allow = S.OverlapBody[o] == b ? S.OverlapCm[o] : Allow;
			}
		}
		return Allow;
	}

	/** The push that keeps X no deeper in each body than its allowance + Extra: two Jacobi passes of the summed
	    excesses along each body's outward normal, each continuous in the depth (zero at the allowance). Returns the
	    offset; OutResidual: the largest depth past (allowance + Extra) left after it, every body re-measured. */
	FVector3f PushOut(const FRideState& S, const FPosed& B, int32 P, bool bHeld, const FVector3f& X0, float Extra,
	                  float& OutResidual)
	{
		const int32 NB = B.PA.Num();
		FVector3f X = X0;
		for (int32 Pass = 0; Pass < 2; ++Pass)
		{
			FVector3f Sum(0.f);
			for (int32 b = 0; b < NB; ++b)
			{
				if ((X - B.BoundC[b]).SizeSquared() > FMath::Square(B.BoundR[b] + S.ThicknessCm + FMath::Max(0.f, -Extra)))
				{
					continue;
				}
				FVector3f N;
				const float Allow = AllowanceOf(S, P, b, bHeld) + Extra;
				const float Excess = CapsuleDepth(X, B.PA[b], B.RA[b], B.PB[b], B.RB[b], N) - Allow;
				if (Excess > 0.f)
				{
					Sum += N * Excess;              // N zero on the axis: no direction to push along
				}
			}
			if (Sum.IsNearlyZero())
			{
				break;
			}
			X += Sum;
		}
		OutResidual = -1.e6f;
		for (int32 b = 0; b < NB; ++b)
		{
			if ((X - B.BoundC[b]).SizeSquared() > FMath::Square(B.BoundR[b] + S.ThicknessCm + FMath::Max(0.f, -Extra)))
			{
				continue;
			}
			FVector3f N;
			OutResidual = FMath::Max(OutResidual,
			                         CapsuleDepth(X, B.PA[b], B.RA[b], B.PB[b], B.RB[b], N) - (AllowanceOf(S, P, b, bHeld) + Extra));
		}
		return X - X0;
	}

	FVector3f ClampLen(const FVector3f& V, float Max)
	{
		const float L = V.Size();
		return L > Max && L > UE_SMALL_NUMBER ? V * (Max / L) : V;
	}

	/** The pre-solve step, on the cloth task: after the cloth's skinning made its animation targets and the pre-
	    simulation transforms computed their velocities (ChaosClothingSimulationSolver.cpp 2140-2188), before the
	    substeps. The previous targets are last step's, pushes included (swapped at 2145): a steady push is not swept in
	    again, only its change is (as the body's own motion is).
	    The held-row limit (when set): per held particle, its offset from the raw target follows the exact push at a
	    bounded speed and acceleration (vector norms, solver time: the step's Dt), aimed at the push predicted one step
	    ahead (bones extrapolated rigidly, at their last step's relative motion; raw targets linearly) when anticipating,
	    then is pushed out again to at most FloorCm past its allowance (the hard floor: a lagging top never sinks
	    deeper). The velocity carried to the next step is the applied one, floor included. Free particles stay exact. */
	void Ride(Chaos::FClothingSimulationSolver* Solver, FRideState& S, FSolverReal Dt)
	{
		const double T0 = FPlatformTime::Seconds();
		++S.Steps;
		for (const Chaos::FClothingSimulationCloth* Cloth : Solver->GetCloths())
		{
			const Chaos::FClothingSimulationSkeletalMesh* Skel = Cloth
				? static_cast<const Chaos::FClothingSimulationSkeletalMesh*>(Cloth->GetMesh()) : nullptr;
			if (!Skel || Skel->GetAsset() != S.Asset)
			{
				continue;
			}
			// the mesh's own interface through the base (FClothingSimulationSkeletalMesh is final, its overrides not
			// exported: HeroClothParticleOffsets.cpp)
			const Chaos::FClothingSimulationMesh* Mesh = Cloth->GetMesh();
			if (Cloth->GetLODIndex(Solver) != 0)
			{
				++S.SkippedLod;
				S.bFresh = true;
				S.bHistory = false;
				return;
			}
			const int32 Range = Cloth->GetParticleRangeId(Solver);
			if (Range == INDEX_NONE || Cloth->GetNumParticles(Solver) != S.NumPoints)
			{
				++S.SkippedMismatch;
				S.bFresh = true;
				S.bHistory = false;
				return;
			}
			const TArray<FTransform>& Bones = Mesh->GetBoneTransforms();   // component space, this step's pose
			// component space to the solver's (ChaosClothingSimulationCollider.cpp 443-450: translation and scale)
			FTransform ToLocalReal = Mesh->GetComponentToWorldTransform();
			ToLocalReal.AddToTranslation(-Solver->GetLocalSpaceLocation());
			const Chaos::FReal Scale = Solver->GetLocalSpaceScale();
			const Chaos::FReal ScaleInv = Scale > UE_SMALL_NUMBER ? 1. / Scale : 1.;
			ToLocalReal.MultiplyScale3D(FVector(ScaleInv));
			ToLocalReal.ScaleTranslation(ScaleInv);
			const int32 NB = S.Bodies.Num();
			for (int32 b = 0; b < NB; ++b)
			{
				if (!Bones.IsValidIndex(S.Bodies[b].Bone))
				{
					++S.SkippedMismatch;
					S.bFresh = true;
					S.bHistory = false;
					return;
				}
			}
			FPosed Now;
			Now.Pose(S.Bodies, [&](int32 b) { return Bones[S.Bodies[b].Bone]; });
			TArrayView<FSolverVec3> Anim = Solver->GetAnimationPositionsView(Range);
			TArrayView<FSolverVec3> Old = Solver->GetOldAnimationPositionsView(Range);
			TArrayView<FSolverVec3> AnimVel = Solver->GetAnimationVelocitiesView(Range);
			TArrayView<Chaos::Softs::FPAndInvM> PInvM = Solver->GetParticlePandInvMsView(Range);
			TArrayView<FSolverVec3> PX = Solver->GetParticleXsView(Range);
			TConstArrayView<FSolverVec3> PV = Solver->GetParticleVsView(Range);
			if (Anim.Num() != S.NumPoints || Old.Num() != S.NumPoints || AnimVel.Num() != S.NumPoints ||
			    PInvM.Num() != S.NumPoints || PX.Num() != S.NumPoints || PV.Num() != S.NumPoints)
			{
				++S.SkippedMismatch;
				S.bFresh = true;
				S.bHistory = false;
				return;
			}
			// whether the solver reset this step (ResetStartPose, ChaosClothingSimulationSolver.cpp 644-663: every
			// particle and its previous target at the raw target, velocity 0; the pre-simulation transforms keep them
			// equal): every free particle on its previous target and at rest. Read as HeroClothParticleOffsets.cpp does.
			bool bReset = true, bAnyFree = false;
			for (int32 P = 0; P < S.NumPoints && bReset; ++P)
			{
				if (PInvM[P].InvM > (FSolverReal)0.)
				{
					bAnyFree = true;
					bReset &= PV[P].IsNearlyZero(0.f) && PX[P] == Old[P];
				}
			}
			bReset &= bAnyFree && !S.bFresh;
			S.Resets += bReset ? 1 : 0;
			const bool bZero = !(Dt > (FSolverReal)0.);
			S.ZeroSteps += bZero ? 1 : 0;
			const float H = bZero ? 0.f : (float)Dt;
			const bool bLimitNow = S.bLimit && S.bHistory && !bReset && !S.bFresh;
			if (S.bLimit && !bLimitNow)
			{
				++S.LimitRestarts;
			}
			// the predicted pose one step ahead: each body's bone advanced by its last step's relative motion (rigid),
			// each raw target linearly
			FPosed Pred;
			const bool bPredict = bLimitNow && S.bAnticipate && !bZero && S.PrevBones.Num() == NB;
			if (bPredict)
			{
				Pred.Pose(S.Bodies, [&](int32 b) {
					const FTransform& Cur = Bones[S.Bodies[b].Bone];
					const FTransform Delta = S.PrevBones[b].Inverse() * Cur;   // last step's motion, component space
					return Cur * Delta;
				});
			}
			if (S.LastOffset.Num() != S.NumPoints)
			{
				S.LastOffset.SetNumZeroed(S.NumPoints);
				S.HeldV.SetNumZeroed(S.NumPoints);
				S.PrevRaw.SetNumZeroed(S.NumPoints);
			}
			int32 Pushed = 0, PushedHeld = 0;
			bool bLimited = false;
			for (int32 P = 0; P < S.NumPoints; ++P)
			{
				const bool bHeld = PInvM[P].InvM == (FSolverReal)0.;   // the solver's own kinematic flag this step
				const FVector3f Raw(ToLocalReal.InverseTransformPosition(FVector(Anim[P])));   // component space
				float Residual = 0.f;
				FVector3f O;
				if (!bHeld && !S.bPushFree)
				{
					O = FVector3f::ZeroVector;          // the held rows only: a free target stays on the skin
				}
				else if (bZero && S.bHistory)
				{
					O = S.LastOffset[P];                // nothing advances on an update of no time
				}
				else
				{
					O = PushOut(S, Now, P, bHeld, Raw, 0.f, Residual);
				}
				if (bHeld && S.bLimit)
				{
					if (bLimitNow && !bZero)
					{
						const FVector3f Prev = S.LastOffset[P];
						FVector3f Aim = O;
						if (bPredict)
						{
							float Unused = 0.f;
							const FVector3f RawPred = Raw + (Raw - S.PrevRaw[P]);
							Aim = PushOut(S, Pred, P, true, RawPred, 0.f, Unused);
						}
						const FVector3f Want = (Aim - Prev) / H;
						const FVector3f V = ClampLen(S.HeldV[P] + ClampLen(Want - S.HeldV[P], S.AccelCmS2 * H), S.SpeedCmS);
						FVector3f X = Prev + V * H;
						float FloorResidual = 0.f;
						const FVector3f Floor = PushOut(S, Now, P, true, Raw + X, S.FloorCm, FloorResidual);
						X += Floor;
						float InPast = 0.f;
						PushOut(S, Now, P, true, Raw + X, 0.f, InPast);   // depth past the allowance as applied
						const FVector3f Applied = (X - Prev) / H;
						S.PeakHeldAccelCmS2 = FMath::Max(S.PeakHeldAccelCmS2, ((Applied - S.HeldV[P]) / H).Size());
						S.PeakLagCm = FMath::Max(S.PeakLagCm, (O - X).Size());
						S.PeakFloorPushCm = FMath::Max(S.PeakFloorPushCm, Floor.Size());
						S.PeakHeldInCm = FMath::Max(S.PeakHeldInCm, InPast);
						S.PeakHeldStepCm = FMath::Max(S.PeakHeldStepCm, (X - Prev).Size());
						S.HeldV[P] = Applied;
						O = X;
						bLimited = true;
					}
					else if (!bZero)
					{
						S.HeldV[P] = FVector3f::ZeroVector;   // (re)started at the exact push, at rest
					}
				}
				if (!bZero)
				{
					S.PrevRaw[P] = Raw;
					// how the total offset turned since the last step (both over 1 cm): readback only, the sum over
					// bodies, not one body's normal
					const FVector3f& Was = S.LastOffset[P];
					const float A0 = Was.Size(), A1 = O.Size();
					if (S.bHistory && !bReset && A0 > 1.f && A1 > 1.f)
					{
						const float Cos = FMath::Clamp(FVector3f::DotProduct(Was, O) / (A0 * A1), -1.f, 1.f);
						const float Deg = FMath::RadiansToDegrees(FMath::Acos(Cos));
						S.PeakTurnDeg = FMath::Max(S.PeakTurnDeg, Deg);
						S.PeakPushChangeCm = FMath::Max(S.PeakPushChangeCm, (O - Was).Size());
						S.Flips += Deg > 90.f ? 1 : 0;
					}
				}
				S.LastOffset[P] = O;
				if (O.IsNearlyZero())
				{
					continue;
				}
				const FSolverVec3 OS(ToLocalReal.TransformVector(FVector(O)));   // to the solver's space
				Anim[P] += OS;
				if (S.bFresh || bReset)
				{
					Old[P] += OS;    // the previous target holds no push yet: none is swept in on this step
				}
				if (bReset)
				{
					// the solver started every particle at its raw target: start it at the pushed one
					PX[P] += OS;
					PInvM[P].P += OS;
				}
				if (!bZero)
				{
					AnimVel[P] = (Anim[P] - Old[P]) / Dt;   // as ApplyPreSimulationTransforms computed it (1881)
				}
				++Pushed;
				PushedHeld += bHeld ? 1 : 0;
				const float Cm = O.Size();
				S.MaxPushCm = FMath::Max(S.MaxPushCm, Cm);
				float& Kind = bHeld ? S.MaxHeldPushCm : S.MaxFreePushCm;
				Kind = FMath::Max(Kind, Cm);
			}
			if (!bZero)
			{
				S.PrevBones.SetNum(NB);
				for (int32 b = 0; b < NB; ++b)
				{
					S.PrevBones[b] = Bones[S.Bodies[b].Bone];
				}
				S.bHistory = true;
			}
			S.LimitedSteps += bLimited ? 1 : 0;
			S.PushedLast = Pushed;
			S.PushedHeldLast = PushedHeld;
			S.bFresh = false;
			++S.Applied;
			const double Us = (FPlatformTime::Seconds() - T0) * 1.e6;
			S.SumUs += Us;
			S.MaxUs = FMath::Max(S.MaxUs, Us);
			return;
		}
		++S.SkippedMismatch;
		S.bHistory = false;
	}

	UClothingAssetCommon* FindAsset(USkeletalMeshComponent* Mesh, const FString& Name)
	{
		USkeletalMesh* Skel = Mesh ? Mesh->GetSkeletalMeshAsset() : nullptr;
		if (!Skel)
		{
			return nullptr;
		}
		for (UClothingAssetBase* Base : Skel->GetMeshClothingAssets())
		{
			UClothingAssetCommon* A = Cast<UClothingAssetCommon>(Base);
			if (A && A->GetName() == Name && A->LodData.Num() > 0)
			{
				return A;
			}
		}
		return nullptr;
	}

	Chaos::FClothingSimulationSolver* FindSolver(USkeletalMeshComponent* Mesh, const UClothingAssetCommon* Asset)
	{
		if (!Mesh || !Asset)
		{
			return nullptr;
		}
		for (FClothingSimulationInstance& Instance : Mesh->GetClothingSimulationInstances())
		{
			IClothingSimulationInterface* Base = Instance.GetClothingSimulation();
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

	/** Removes the entry's callback when the component still runs the solver it was set on. Cloth task idle. */
	void Unregister(USkeletalMeshComponent* Mesh, FRideEntry& Entry)
	{
		if (Mesh && Entry.Solver && FindSolver(Mesh, Entry.Asset.Get()) == Entry.Solver)
		{
			Entry.Solver->RemovePreAdvanceCallback(Entry.Handle);
		}
	}

	void PruneDead()
	{
		for (auto It = Rides.CreateIterator(); It; ++It)
		{
			if (!It.Key().IsValid())
			{
				It.RemoveCurrent();
			}
		}
	}

	FRideEntry* EntryOf(USkeletalMeshComponent* Mesh, const FString& AssetName)
	{
		if (TArray<FRideEntry>* Entries = Rides.Find(Mesh))
		{
			for (FRideEntry& E : *Entries)
			{
				if (E.AssetName == AssetName)
				{
					return &E;
				}
			}
		}
		return nullptr;
	}

	/** Whether the entry's callback still runs: the component's current solver for its asset is the one the callback
	    was added to. SetClothBendingElements, SetClothingPhysicsAsset (both re-register the component), any other
	    re-register, a mesh or LOD change rebuild the simulation and its solver; the old callback went with the old
	    solver, and the entry is left describing a ride that no longer runs. Cloth task idle. */
	bool Live(USkeletalMeshComponent* Mesh, const FRideEntry& E)
	{
		return Mesh && E.Solver && E.Asset.IsValid() && FindSolver(Mesh, E.Asset.Get()) == E.Solver;
	}

	FString NotLive(const FString& AssetName)
	{
		return FString::Printf(TEXT("the cloth ride on %s no longer runs: the component's cloth simulation was rebuilt "
		                            "since it was set (a re-register, a physics asset, bending or LOD change). Set the "
		                            "ride again (SetClothSurfaceRide)"), *AssetName);
	}

	void ResetPeaks(FRideState& S)
	{
		S.PeakLagCm = 0.f;
		S.PeakFloorPushCm = 0.f;
		S.PeakHeldInCm = -1.e6f;
		S.PeakHeldAccelCmS2 = 0.f;
		S.PeakHeldStepCm = 0.f;
		S.PeakTurnDeg = 0.f;
		S.PeakPushChangeCm = 0.f;
		S.Flips = 0;
	}
}

FString UHeroDynamicsTools::SetClothSurfaceRide(USkeletalMeshComponent* Mesh, const FString& AssetName,
                                               UPhysicsAsset* ReferenceBodies, bool bEnable)
{
	using namespace HeroSurfaceRide;
	if (!Mesh || !Mesh->GetSkeletalMeshAsset())
	{
		return Fail(TEXT("no skeletal mesh component with a mesh"));
	}
	Mesh->WaitForExistingParallelClothSimulation_GameThread();   // FPhysicsSolverEvents: "Events are not threadsafe"
	PruneDead();
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetStringField(TEXT("asset"), AssetName);
	if (TArray<FRideEntry>* Entries = Rides.Find(Mesh))
	{
		for (int32 i = Entries->Num() - 1; i >= 0; --i)
		{
			if ((*Entries)[i].AssetName == AssetName)
			{
				Unregister(Mesh, (*Entries)[i]);
				Entries->RemoveAt(i);
			}
		}
	}
	if (!bEnable)
	{
		Obj->SetBoolField(TEXT("removed"), true);
		return ToJson(Obj);
	}
	UClothingAssetCommon* Asset = FindAsset(Mesh, AssetName);
	if (!Asset)
	{
		return Fail(FString::Printf(TEXT("no clothing asset %s with a LOD 0 on this mesh"), *AssetName));
	}
	if (!ReferenceBodies)
	{
		return Fail(TEXT("no reference bodies (the cloth collision physics asset)"));
	}
	const UChaosClothConfig* Config = Asset->GetClothConfig<UChaosClothConfig>();
	if (!Config)
	{
		return Fail(FString::Printf(TEXT("clothing asset %s has no Chaos config"), *AssetName));
	}
	Chaos::FClothingSimulationSolver* Solver = FindSolver(Mesh, Asset);
	if (!Solver)
	{
		return Fail(FString::Printf(TEXT("no running Chaos cloth simulation of %s on this component"), *AssetName));
	}
	const USkeletalMesh* Skel = Mesh->GetSkeletalMeshAsset();
	TSharedPtr<FRideState> State = MakeShared<FRideState>();
	State->Asset = Asset;
	State->Bodies = BodiesOf(Skel, ReferenceBodies);
	if (State->Bodies.Num() == 0)
	{
		return Fail(TEXT("the reference bodies have no sphere, capsule or tapered capsule on a bone of this mesh"));
	}
	State->ThicknessCm = Config->CollisionThickness;
	// the reference pose, component space (parents precede children in a reference skeleton)
	const FReferenceSkeleton& Ref = Skel->GetRefSkeleton();
	const TArray<FTransform>& Local = Ref.GetRefBonePose();
	TArray<FTransform> Cs;
	Cs.SetNum(Local.Num());
	for (int32 i = 0; i < Local.Num(); ++i)
	{
		const int32 Parent = Ref.GetParentIndex(i);
		Cs[i] = Parent == INDEX_NONE ? Local[i] : Local[i] * Cs[Parent];
	}
	const FClothPhysicalMeshData& Phys = Asset->LodData[0].PhysicalMeshData;   // reference pose, component space
	State->NumPoints = Phys.Vertices.Num();
	State->OverlapStart.Reserve(State->NumPoints + 1);
	int32 Inside = 0;
	float MaxAllow = 0.f;
	for (int32 P = 0; P < State->NumPoints; ++P)
	{
		State->OverlapStart.Add(State->OverlapBody.Num());
		bool bIn = false;
		for (int32 b = 0; b < State->Bodies.Num(); ++b)
		{
			const FBody& B = State->Bodies[b];
			const FTransform& T = Cs[B.Bone];
			FVector3f N;
			const float D = CapsuleDepth(Phys.Vertices[P], FVector3f(T.TransformPosition(FVector(B.A))), B.Ra,
			                             FVector3f(T.TransformPosition(FVector(B.B))), B.Rb, N);
			if (D > -State->ThicknessCm)
			{
				State->OverlapBody.Add(b);
				State->OverlapCm.Add(D);
				bIn |= D > 0.f;
				MaxAllow = FMath::Max(MaxAllow, D);
			}
		}
		Inside += bIn ? 1 : 0;
	}
	State->OverlapStart.Add(State->OverlapBody.Num());
	FRideEntry Entry;
	Entry.Solver = Solver;
	Entry.State = State;
	Entry.Asset = Asset;
	Entry.AssetName = AssetName;
	Entry.Handle = Solver->AddPreAdvanceCallback(FSolverPreAdvance::FDelegate::CreateLambda(
		[Solver, State](Chaos::FReal Dt) { Ride(Solver, *State, (FSolverReal)Dt); }));
	Rides.FindOrAdd(Mesh).Add(MoveTemp(Entry));
	Obj->SetNumberField(TEXT("particles"), State->NumPoints);
	Obj->SetNumberField(TEXT("thickness_cm"), State->ThicknessCm);
	Obj->SetNumberField(TEXT("bodies"), State->Bodies.Num());
	Obj->SetNumberField(TEXT("allowance_inside"), Inside);
	Obj->SetNumberField(TEXT("allowance_max_cm"), MaxAllow);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::SetClothSurfaceRideLimit(USkeletalMeshComponent* Mesh, const FString& AssetName,
                                                    float SpeedCmS, float AccelCmS2, float FloorCm, bool bAnticipate,
                                                    bool bEnable)
{
	using namespace HeroSurfaceRide;
	if (!Mesh)
	{
		return Fail(TEXT("no component"));
	}
	if (bEnable && !(FMath::IsFinite(SpeedCmS) && SpeedCmS > 0.f && FMath::IsFinite(AccelCmS2) && AccelCmS2 > 0.f &&
	                 FMath::IsFinite(FloorCm) && FloorCm >= 0.f))
	{
		return Fail(FString::Printf(TEXT("speed %f cm/s and acceleration %f cm/s^2 must be finite and above 0, the floor "
		                                 "%f cm finite and at least 0"), SpeedCmS, AccelCmS2, FloorCm));
	}
	Mesh->WaitForExistingParallelClothSimulation_GameThread();
	PruneDead();
	FRideEntry* E = EntryOf(Mesh, AssetName);
	if (!E)
	{
		return Fail(FString::Printf(TEXT("no cloth ride set on %s on this component (SetClothSurfaceRide first)"), *AssetName));
	}
	if (!Live(Mesh, *E))
	{
		return Fail(NotLive(AssetName));
	}
	FRideState& S = *E->State;
	S.bLimit = bEnable;
	S.SpeedCmS = bEnable ? SpeedCmS : 0.f;
	S.AccelCmS2 = bEnable ? AccelCmS2 : 0.f;
	S.FloorCm = bEnable ? FloorCm : 0.f;
	S.bAnticipate = bEnable && bAnticipate;
	S.bHistory = false;                                  // starts at the exact push, at rest
	ResetPeaks(S);
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetStringField(TEXT("asset"), AssetName);
	Obj->SetBoolField(TEXT("limit"), S.bLimit);
	Obj->SetNumberField(TEXT("speed_cm_s"), S.SpeedCmS);
	Obj->SetNumberField(TEXT("accel_cm_s2"), S.AccelCmS2);
	Obj->SetNumberField(TEXT("floor_cm"), S.FloorCm);
	Obj->SetBoolField(TEXT("anticipate"), S.bAnticipate);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::SetClothSurfaceRideFree(USkeletalMeshComponent* Mesh, const FString& AssetName, bool bPushFree)
{
	using namespace HeroSurfaceRide;
	if (!Mesh)
	{
		return Fail(TEXT("no component"));
	}
	Mesh->WaitForExistingParallelClothSimulation_GameThread();
	PruneDead();
	FRideEntry* E = EntryOf(Mesh, AssetName);
	if (!E)
	{
		return Fail(FString::Printf(TEXT("no cloth ride set on %s on this component (SetClothSurfaceRide first)"), *AssetName));
	}
	if (!Live(Mesh, *E))
	{
		return Fail(NotLive(AssetName));
	}
	E->State->bPushFree = bPushFree;
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetStringField(TEXT("asset"), AssetName);
	Obj->SetBoolField(TEXT("push_free"), E->State->bPushFree);
	return ToJson(Obj);
}

FString UHeroDynamicsTools::ClothSurfaceRideStatus(USkeletalMeshComponent* Mesh, bool bResetPeaks)
{
	using namespace HeroSurfaceRide;
	if (!Mesh)
	{
		return Fail(TEXT("no component"));
	}
	Mesh->WaitForExistingParallelClothSimulation_GameThread();
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	const TSharedRef<FJsonObject> Assets = MakeShared<FJsonObject>();
	TArray<FString> Stale;
	if (TArray<FRideEntry>* Entries = Rides.Find(Mesh))
	{
		for (FRideEntry& E : *Entries)
		{
			FRideState& S = *E.State;
			const TSharedRef<FJsonObject> A = MakeShared<FJsonObject>();
			const bool bLive = Live(Mesh, E);
			if (!bLive)
			{
				Stale.Add(E.AssetName);
			}
			A->SetBoolField(TEXT("solver_same"), bLive);
			A->SetNumberField(TEXT("steps"), (double)S.Steps);
			A->SetNumberField(TEXT("applied"), (double)S.Applied);
			A->SetNumberField(TEXT("skipped_lod"), (double)S.SkippedLod);
			A->SetNumberField(TEXT("skipped_mismatch"), (double)S.SkippedMismatch);
			A->SetNumberField(TEXT("zero_steps"), (double)S.ZeroSteps);
			A->SetNumberField(TEXT("resets"), (double)S.Resets);
			A->SetNumberField(TEXT("bodies"), S.Bodies.Num());
			A->SetNumberField(TEXT("thickness_cm"), S.ThicknessCm);
			A->SetNumberField(TEXT("pushed_last"), S.PushedLast);
			A->SetNumberField(TEXT("pushed_held_last"), S.PushedHeldLast);
			A->SetNumberField(TEXT("max_push_cm"), S.MaxPushCm);
			A->SetNumberField(TEXT("max_held_push_cm"), S.MaxHeldPushCm);
			A->SetNumberField(TEXT("max_free_push_cm"), S.MaxFreePushCm);
			A->SetNumberField(TEXT("mean_us"), S.Applied ? S.SumUs / (double)S.Applied : 0.);
			A->SetNumberField(TEXT("max_us"), S.MaxUs);
			const TSharedRef<FJsonObject> L = MakeShared<FJsonObject>();
			L->SetBoolField(TEXT("on"), S.bLimit);
			L->SetNumberField(TEXT("speed_cm_s"), S.SpeedCmS);
			L->SetNumberField(TEXT("accel_cm_s2"), S.AccelCmS2);
			L->SetNumberField(TEXT("floor_cm"), S.FloorCm);
			L->SetBoolField(TEXT("anticipate"), S.bAnticipate);
			L->SetNumberField(TEXT("limited_steps"), (double)S.LimitedSteps);
			L->SetNumberField(TEXT("restarts"), (double)S.LimitRestarts);
			// peaks since the last reset of them: the held rows as applied (the callback's endpoints, not the
			// substeps between them)
			L->SetNumberField(TEXT("peak_lag_cm"), S.PeakLagCm);
			L->SetNumberField(TEXT("peak_floor_push_cm"), S.PeakFloorPushCm);
			L->SetNumberField(TEXT("peak_held_in_cm"), S.PeakHeldInCm);
			L->SetNumberField(TEXT("peak_held_accel_cm_s2"), S.PeakHeldAccelCmS2);
			L->SetNumberField(TEXT("peak_held_step_cm"), S.PeakHeldStepCm);
			A->SetObjectField(TEXT("limit"), L);
			A->SetBoolField(TEXT("push_free"), S.bPushFree);
			A->SetNumberField(TEXT("peak_turn_deg"), S.PeakTurnDeg);
			A->SetNumberField(TEXT("peak_push_change_cm"), S.PeakPushChangeCm);
			A->SetNumberField(TEXT("flips"), (double)S.Flips);
			Assets->SetObjectField(E.AssetName, A);
			if (bResetPeaks)
			{
				ResetPeaks(S);
			}
		}
	}
	Obj->SetObjectField(TEXT("assets"), Assets);
	if (Stale.Num())
	{
		// the counters above are kept for the record, but a status of a ride that no longer runs is not a pass
		Obj->SetBoolField(TEXT("ok"), false);
		Obj->SetStringField(TEXT("error"), NotLive(FString::Join(Stale, TEXT(", "))));
	}
	return ToJson(Obj);
}

void UHeroDynamicsTools::RemoveAllClothSurfaceRides()
{
	using namespace HeroSurfaceRide;
	for (TPair<TWeakObjectPtr<USkeletalMeshComponent>, TArray<FRideEntry>>& Pair : Rides)
	{
		USkeletalMeshComponent* Mesh = Pair.Key.Get();
		if (!Mesh)
		{
			continue;
		}
		Mesh->WaitForExistingParallelClothSimulation_GameThread();
		for (FRideEntry& E : Pair.Value)
		{
			Unregister(Mesh, E);
		}
	}
	Rides.Empty();
}

PRAGMA_ENABLE_DEPRECATION_WARNINGS
