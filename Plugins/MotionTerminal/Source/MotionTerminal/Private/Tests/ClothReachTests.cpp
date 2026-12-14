#include "CoreMinimal.h"

#if WITH_AUTOMATION_TESTS

#include "HeroDynamicsTools.h"
#include "Misc/AutomationTest.h"
#include "PointWeightMap.h"
#include "SkeletalMeshTypes.h"

// HeroDynamics::ClothReach, the reach the cloth penetration measure uses to leave out pinned vertices (a vertex whose
// every simulation particle Chaos holds kinematic is the skin, not cloth). Pure data: a synthetic mapping and a painted
// max-distance map, no asset, no editor world.

namespace
{
	/** One influence of a render vertex onto the simulation particles A, B, C; Unused marks it 0xFFFF (no simulation). */
	FMeshToMeshVertData Influence(uint16 A, uint16 B, uint16 C, bool bUnused = false)
	{
		FMeshToMeshVertData M;
		FMemory::Memzero(M.PositionBaryCoordsAndDist);
		FMemory::Memzero(M.NormalBaryCoordsAndDist);
		FMemory::Memzero(M.TangentBaryCoordsAndDist);
		M.SourceMeshVertIndices[0] = A;
		M.SourceMeshVertIndices[1] = B;
		M.SourceMeshVertIndices[2] = C;
		M.SourceMeshVertIndices[3] = bUnused ? 0xFFFF : 0;
		return M;
	}

	FPointWeightMap Painted(std::initializer_list<float> Values)
	{
		FPointWeightMap Map;
		Map.Values = TArray<float>(Values);
		return Map;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FClothReachTest,
	"MotionTerminal.Verify.ClothReach",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FClothReachTest::RunTest(const FString& Parameters)
{
	const float Pinned = HeroDynamics::PinnedReachCm;
	TArray<float> Reach;

	// Particles 0-1 painted 0 (pinned), 2-3 free (5 and 8 cm): one influence per vertex, three vertices.
	const FPointWeightMap Map = Painted({0.f, 0.f, 5.f, 8.f});
	TArray<FMeshToMeshVertData> One = {Influence(0, 1, 0), Influence(0, 1, 2), Influence(2, 3, 3)};
	HeroDynamics::ClothReach(One, 3, &Map, 1.f, Reach);
	if (TestEqual(TEXT("one reach per render vertex"), Reach.Num(), 3))
	{
		TestTrue(TEXT("every source pinned: under the kinematic threshold, so excluded"), Reach[0] < Pinned);
		TestEqual(TEXT("one free source keeps the vertex: its reach is that source's"), Reach[1], 5.f);
		TestEqual(TEXT("the largest of the triangle's sources"), Reach[2], 8.f);
	}

	// The component's max-distance scale applies: scale 0 pins everything a free particle would have moved, 2 doubles it.
	HeroDynamics::ClothReach(One, 3, &Map, 0.f, Reach);
	TestTrue(TEXT("scale 0 leaves every vertex pinned"), Reach.Num() == 3 && Reach[1] < Pinned && Reach[2] < Pinned);
	HeroDynamics::ClothReach(One, 3, &Map, 2.f, Reach);
	TestTrue(TEXT("scale 2 doubles the reach"), Reach.Num() == 3 && Reach[1] == 10.f && Reach[2] == 16.f);

	// A painted value under the threshold stays pinned at any scale: Chaos holds the particle kinematic before the scale.
	const FPointWeightMap Barely = Painted({0.05f});
	TArray<FMeshToMeshVertData> Tiny = {Influence(0, 0, 0)};
	HeroDynamics::ClothReach(Tiny, 1, &Barely, 10.f, Reach);
	TestTrue(TEXT("a particle painted under the threshold is pinned whatever the scale"), Reach.Num() == 1 && Reach[0] < Pinned);

	// Two influences per vertex (K = 2, vertex-major): the largest over the valid ones; an 0xFFFF one is ignored, even
	// though its source indices would read a free particle.
	TArray<FMeshToMeshVertData> Two = {
		Influence(0, 0, 0), Influence(2, 2, 2),                 // vertex 0: pinned and 5 cm -> 5
		Influence(3, 3, 3, true), Influence(0, 1, 0),            // vertex 1: the 8 cm one is unused -> pinned
		Influence(0, 0, 0, true), Influence(1, 1, 1, true)};     // vertex 2: no valid influence -> 0
	HeroDynamics::ClothReach(Two, 3, &Map, 1.f, Reach);
	if (TestEqual(TEXT("K = 2: one reach per render vertex"), Reach.Num(), 3))
	{
		TestEqual(TEXT("multiple influences: the largest"), Reach[0], 5.f);
		TestTrue(TEXT("an unused (0xFFFF) influence is ignored"), Reach[1] < Pinned);
		TestEqual(TEXT("no valid influence reads 0"), Reach[2], 0.f);
	}

	// Missing data never excludes a vertex: no painted map, a particle index past the map, a mapping that does not divide.
	HeroDynamics::ClothReach(One, 3, nullptr, 1.f, Reach);
	TestTrue(TEXT("no painted map: nothing is known to be pinned"),
		Reach.Num() == 3 && Reach[0] > Pinned && Reach[1] > Pinned && Reach[2] > Pinned);
	HeroDynamics::ClothReach(One, 2, &Map, 1.f, Reach);
	TestTrue(TEXT("a mapping that does not divide into its vertices excludes nothing"),
		Reach.Num() == 2 && Reach[0] > Pinned && Reach[1] > Pinned);
	TArray<FMeshToMeshVertData> Past = {Influence(7, 8, 9)};
	HeroDynamics::ClothReach(Past, 1, &Map, 1.f, Reach);
	TestTrue(TEXT("sources past the map add no reach"), Reach.Num() == 1 && Reach[0] < Pinned);
	return true;
}

#endif // WITH_AUTOMATION_TESTS
