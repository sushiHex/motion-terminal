#include "RenderSessionTools.h"

#include "Editor.h"
#include "Engine/Engine.h"
#include "Engine/EngineCustomTimeStep.h"
#include "Engine/GameViewportClient.h"
#include "Misc/App.h"
#include "HeroToolJson.h"

#include UE_INLINE_GENERATED_CPP_BY_NAME(RenderSessionTools)

#define LOCTEXT_NAMESPACE "MotionTerminalRenderSession"

FString URenderSessionTools::SetEditorViewportsRealtime(bool bRealtime)
{
	if (!GEditor)
	{
		return HeroToolJson::Fail(TEXT("no editor"));
	}
	const FText Owner = LOCTEXT("RenderOverride", "MotionTerminal render");
	GEditor->RemoveViewportsRealtimeOverride(Owner);        // never stacked: one override, or none
	if (!bRealtime)
	{
		GEditor->SetViewportsRealtimeOverride(false, Owner);
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetBoolField(TEXT("realtime"), bRealtime);
	return HeroToolJson::ToJson(Obj);
}

FString URenderSessionTools::SetPlayWorldRendering(bool bRender)
{
	if (!GEngine)
	{
		return HeroToolJson::Fail(TEXT("no engine"));
	}
	int32 Viewports = 0;
	for (const FWorldContext& Context : GEngine->GetWorldContexts())
	{
		if (Context.WorldType == EWorldType::PIE && Context.GameViewport)
		{
			Context.GameViewport->bDisableWorldRendering = !bRender;
			++Viewports;
		}
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetBoolField(TEXT("render"), bRender);
	Obj->SetNumberField(TEXT("viewports"), Viewports);
	return HeroToolJson::ToJson(Obj);
}

FString URenderSessionTools::GetEngineTimeState()
{
	if (!GEngine)
	{
		return HeroToolJson::Fail(TEXT("no engine"));
	}
	const UEngineCustomTimeStep* Step = GEngine->GetCustomTimeStep();
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetStringField(TEXT("custom_time_step"), Step ? Step->GetClass()->GetName() : FString());
	Obj->SetBoolField(TEXT("use_fixed_time_step"), FApp::UseFixedTimeStep());
	Obj->SetNumberField(TEXT("fixed_delta_time"), FApp::GetFixedDeltaTime());
	Obj->SetNumberField(TEXT("delta_time"), FApp::GetDeltaTime());
	Obj->SetNumberField(TEXT("current_time"), FApp::GetCurrentTime());
	return HeroToolJson::ToJson(Obj);
}

FString URenderSessionTools::ResetEngineTimeState()
{
	if (!GEngine)
	{
		return HeroToolJson::Fail(TEXT("no engine"));
	}
	FString ClearedStep;
	UEngineCustomTimeStep* Step = GEngine->GetCustomTimeStep();
	for (const UClass* Class = Step ? Step->GetClass() : nullptr; Class; Class = Class->GetSuperClass())
	{
		if (Class->GetName() == TEXT("MoviePipelineCustomTimeStep"))     // MovieRenderPipelineCore: not a dependency
		{
			ClearedStep = Step->GetClass()->GetName();
			GEngine->SetCustomTimeStep(nullptr);
			break;
		}
	}
	const bool bClearedFixed = FApp::UseFixedTimeStep();
	if (bClearedFixed)
	{
		FApp::SetUseFixedTimeStep(false);
	}
	const TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
	Obj->SetBoolField(TEXT("ok"), true);
	Obj->SetBoolField(TEXT("changed"), !ClearedStep.IsEmpty() || bClearedFixed);
	Obj->SetStringField(TEXT("cleared_custom_time_step"), ClearedStep);
	Obj->SetBoolField(TEXT("cleared_fixed_time_step"), bClearedFixed);
	return HeroToolJson::ToJson(Obj);
}

#undef LOCTEXT_NAMESPACE
