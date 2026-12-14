#pragma once

#include "ToolsetRegistry/ToolsetDefinition.h"
#include "RenderSessionTools.generated.h"

/** What a Movie Render Queue session in the automation editor needs from the editor itself, which Python cannot reach.
    Used by Scripts/mrq_render.py around every render. */
UCLASS()
class URenderSessionTools : public UToolsetDefinition
{
	GENERATED_BODY()

public:
	/** Stops (false) or restores (true) every editor viewport's realtime rendering while a render runs, as entering
	    play-in-viewport does (UEditorEngine::SetViewportsRealtimeOverride). The Movie Render Queue renders in its own
	    PIE window and the level viewport kept drawing the editor world in every render frame: two scenes on the GPU,
	    each with its own virtual shadow map pool, Lumen scene and distance fields (rhi.DumpResourceMemory
	    mid-render). Restoring removes only this override. Not held for a whole session: idle, the paused viewports
	    saved 0.6% of the GPU (7.7 -> 7.1%). Returns JSON {"ok", "realtime"}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Render", meta = (AICallable))
	static FString SetEditorViewportsRealtime(bool bRealtime);

	/** Stops (false) or restores (true) the play world's drawing in every PIE game viewport
	    (UGameViewportClient::bDisableWorldRendering): the world still ticks, animates and simulates (cloth is not tied
	    to visibility, SkeletalMeshComponent.cpp:848; the drive's pawns always tick their pose), only nothing is drawn.
	    For a drive that measures and renders nothing (drawing is load the drive does not need, and it slows
	    everything else on the machine). Returns JSON {"ok", "render", "viewports"}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Render", meta = (AICallable))
	static FString SetPlayWorldRendering(bool bRender);

	/** Reads the engine's time state, read-only: the installed custom time step's class name (empty when none), whether
	    the fixed time step is on and its delta, and the delta and current time the engine last ticked with. After a
	    render the next play world must advance time; this shows why one does not (issue #78: a Movie Render Queue
	    custom time step left on the engine would starve it of delta time).
	    Returns JSON {"ok", "custom_time_step", "use_fixed_time_step", "fixed_delta_time", "delta_time",
	    "current_time"}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Render", meta = (AICallable))
	static FString GetEngineTimeState();

	/** Puts the engine's time back the way it is outside a render: removes the installed custom time step when it is a
	    Movie Render Queue one (UMoviePipelineCustomTimeStep, matched by class name up the class chain, so this module
	    does not depend on the plugin) and turns the fixed time step off. Idempotent: nothing to undo changes nothing.
	    Returns JSON {"ok", "changed", "cleared_custom_time_step" (the class name removed, or empty),
	    "cleared_fixed_time_step"}. */
	UFUNCTION(BlueprintCallable, Category = "MotionTerminal|Render", meta = (AICallable))
	static FString ResetEngineTimeState();
};
