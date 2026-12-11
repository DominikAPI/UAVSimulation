// LearningManager.cpp
#include "LearningManager.h"

#include "Kismet/GameplayStatics.h"
#include "LearningAgentsManager.h"
#include "LearningAgentsNeuralNetwork.h"

#include "UAVActor.h"
#include "UAVInteractor.h"
#include "UAVScenarioComponent.h"
#include "UAVTrainingEnvironment.h"
#include "DrawDebugHelpers.h"
#include "UAVTarget.h"

DEFINE_LOG_CATEGORY_STATIC(LogUAVLearning, Log, All);

ALearningManager::ALearningManager()
{
	PrimaryActorTick.bCanEverTick = true;
	// Observe the state after this frame's physics results have been applied.
	PrimaryActorTick.TickGroup = TG_PostPhysics;

	SceneRoot = CreateDefaultSubobject<USceneComponent>(TEXT("SceneRoot"));
	RootComponent = SceneRoot;

	Manager = CreateDefaultSubobject<ULearningAgentsManager>(TEXT("LearningAgentsManager"));
	Scenario = CreateDefaultSubobject<UUAVScenarioComponent>(TEXT("Scenario"));

	TrainerSettings.MaxEpisodeStepNum = 1200;        // >= environment episode length (120 s at 10 Hz)
	TrainingSettings.DiscountFactor = 0.99f;         // ~100 steps = ~10 s horizon at 10 Hz
	TrainingSettings.bUseTensorboard = true;         // reward curves for the thesis
	TrainingGameSettings.bUseFixedTimeStep = true;
	TrainingGameSettings.FixedTimeStepFrequency = 60.f; // must be compatible with the async physics step
}

void ALearningManager::BeginPlay()
{
	Super::BeginPlay();

	Manager->SetMaxAgentNum(MaxAgentNumber);

	bLearningReady = SetupLearning();
	if (!bLearningReady)
	{
		UE_LOG(LogUAVLearning, Error, TEXT("Learning setup failed, manager is inactive."));
		return;
	}

	CollectAgents();
}

bool ALearningManager::SetupLearning()
{
	ULearningAgentsManager* ManagerPtr = Manager;

	ULearningAgentsInteractor* InteractorPtr = ULearningAgentsInteractor::MakeInteractor(
		ManagerPtr, UUAVInteractor::StaticClass(), TEXT("UAVInteractor"));
	Interactor = Cast<UUAVInteractor>(InteractorPtr);
	if (Interactor == nullptr)
	{
		return false;
	}

	const bool bTraining = (RunMode == ELearningRunMode::Training);

	ULearningAgentsNeuralNetwork* EncoderPtr = EncoderNetwork;
	ULearningAgentsNeuralNetwork* PolicyPtr = PolicyNetwork;
	ULearningAgentsNeuralNetwork* DecoderPtr = DecoderNetwork;

	const bool bUsePolicySnapshots = !PolicySnapshot.FilePath.IsEmpty();
	if (bUsePolicySnapshots)
	{
		// Encoder, policy and decoder must come from the same iteration.
		if (!ensureMsgf((EncoderPtr != nullptr) && (PolicyPtr != nullptr) && (DecoderPtr != nullptr)
			&& !EncoderSnapshot.FilePath.IsEmpty() && !DecoderSnapshot.FilePath.IsEmpty(),
			TEXT("Policy snapshot set, but a network asset or the encoder/decoder snapshot path is missing.")))
		{
			return false;
		}

		// Snapshots override the network assets (the weights are written into the assets in memory).
		EncoderPtr->LoadNetworkFromSnapshot(EncoderSnapshot);
		PolicyPtr->LoadNetworkFromSnapshot(PolicySnapshot);
		DecoderPtr->LoadNetworkFromSnapshot(DecoderSnapshot);
		UE_LOG(LogUAVLearning, Log, TEXT("Policy loaded from snapshot: %s"), *PolicySnapshot.FilePath);
	}

	// Never reinitialize on top of freshly loaded snapshots.
	const bool bReinitialize = bTraining && bReinitializeNetworks && !bUsePolicySnapshots;

	Policy = ULearningAgentsPolicy::MakePolicy(
		ManagerPtr, InteractorPtr, ULearningAgentsPolicy::StaticClass(), TEXT("UAVPolicy"),
		EncoderPtr, PolicyPtr, DecoderPtr,
		bReinitialize, bReinitialize, bReinitialize,
		PolicySettings, Seed);

	if (Policy == nullptr)
	{
		return false;
	}

	return bTraining ? SetupTraining(ManagerPtr, InteractorPtr) : true;
}

bool ALearningManager::SetupTraining(ULearningAgentsManager* ManagerPtr, ULearningAgentsInteractor* InteractorPtr)
{
	ULearningAgentsPolicy* PolicyPtr = Policy;
	ULearningAgentsNeuralNetwork* CriticNetworkPtr = CriticNetwork;

	const bool bUseCriticSnapshot = !CriticSnapshot.FilePath.IsEmpty();
	if (bUseCriticSnapshot)
	{
		if (!ensureMsgf(CriticNetworkPtr != nullptr, TEXT("Critic snapshot set, but no critic network asset.")))
		{
			return false;
		}
		CriticNetworkPtr->LoadNetworkFromSnapshot(CriticSnapshot);
		UE_LOG(LogUAVLearning, Log, TEXT("Critic loaded from snapshot: %s"), *CriticSnapshot.FilePath);
	}

	Critic = ULearningAgentsCritic::MakeCritic(
		ManagerPtr, InteractorPtr, PolicyPtr, ULearningAgentsCritic::StaticClass(), TEXT("UAVCritic"),
		CriticNetworkPtr, bReinitializeNetworks && !bUseCriticSnapshot, CriticSettings, Seed);

	if (Critic == nullptr)
	{
		return false;
	}	

	ULearningAgentsTrainingEnvironment* EnvironmentPtr = ULearningAgentsTrainingEnvironment::MakeTrainingEnvironment(
		ManagerPtr, UUAVTrainingEnvironment::StaticClass(), TEXT("UAVTrainingEnvironment"));
	Environment = Cast<UUAVTrainingEnvironment>(EnvironmentPtr);
	if (Environment == nullptr)
	{
		return false;
	}
	Environment->SetScenario(Scenario);

	// Python trainer process and the shared-memory link to it.
	FLearningAgentsSharedMemoryTrainerProcess TrainerProcess =
		ULearningAgentsCommunicatorLibrary::SpawnSharedMemoryTrainingProcess(TrainerProcessSettings, SharedMemorySettings);
	const FLearningAgentsCommunicator Communicator =
		ULearningAgentsCommunicatorLibrary::MakeSharedMemoryCommunicator(TrainerProcess, TrainerProcessSettings, SharedMemorySettings);

	ULearningAgentsCritic* CriticPtr = Critic;
	Trainer = ULearningAgentsPPOTrainer::MakePPOTrainer(
		ManagerPtr, InteractorPtr, EnvironmentPtr, PolicyPtr, CriticPtr, Communicator,
		ULearningAgentsPPOTrainer::StaticClass(), TEXT("UAVTrainer"), TrainerSettings);

	return Trainer != nullptr;
}

void ALearningManager::CollectAgents()
{
	TArray<AActor*> Found;
	UGameplayStatics::GetAllActorsOfClass(GetWorld(), AUAVActor::StaticClass(), Found);

	for (AActor* Actor : Found)
	{
		RegisterAgent(Cast<AUAVActor>(Actor));
	}

	UE_LOG(LogUAVLearning, Log, TEXT("Registered %d UAV agents."), RegisteredUAVs.Num());
}

void ALearningManager::RegisterAgent(AUAVActor* Agent)
{
	// Already registered (AgentId defaults to INDEX_NONE in AUAVActor).
	if (!IsValid(Agent) || (Agent->GetAgentId() != INDEX_NONE))
	{
		return;
	}

	const int32 AgentId = Manager->AddAgent(Agent);
	if (AgentId == INDEX_NONE)
	{
		UE_LOG(LogUAVLearning, Warning, TEXT("AddAgent failed for %s (MaxAgentNumber = %d)."),
			*Agent->GetName(), MaxAgentNumber);
		return;
	}

	Agent->SetAgentId(AgentId);
	RegisteredUAVs.Add(Agent);
}

void ALearningManager::ResetAllAgentsForInference()
{
	for (const TWeakObjectPtr<AUAVActor>& WeakUAV : RegisteredUAVs)
	{
		if (AUAVActor* UAV = WeakUAV.Get())
		{
			if (bInferenceUsesScenario && (Scenario != nullptr))
			{
				Scenario->ResetAgent(*UAV, UAV->GetAgentId());
			}
			else
			{
				UAV->ApplyInitialState();
			}
		}
	}
}

void ALearningManager::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	if (!bLearningReady)
	{
		return;
	}

	// First tick: every UAV has run BeginPlay by now.
	// In training, RunTraining resets all agents through the environment on begin.
	if (!bInitialResetDone)
	{
		bInitialResetDone = true;
		if (RunMode == ELearningRunMode::Inference)
		{
			ResetAllAgentsForInference();
		}
	}

	if (bDrawTargetDebug)
	{
		DrawTargetDebug();
	}

	if ((RunMode == ELearningRunMode::Inference) && bInferenceUsesScenario && (Scenario != nullptr))
	{
		UpdateInferenceTargets();
	}

	DecisionAccumulator += DeltaTime;
	// Epsilon: 6 * (1/60) can round to slightly below 0.1 in float.
	if ((DecisionAccumulator + KINDA_SMALL_NUMBER) < DecisionInterval)
	{
		return;
	}

	DecisionAccumulator -= DecisionInterval;
	// After a hitch, skip missed decisions instead of running several in one frame.
	DecisionAccumulator = FMath::Clamp(DecisionAccumulator, 0.f, DecisionInterval);

	for (const TWeakObjectPtr<AUAVActor>& WeakUAV : RegisteredUAVs)
	{
		if (AUAVActor* UAV = WeakUAV.Get())
		{
			UAV->UpdateSensors();
		}
	}

	if (RunMode == ELearningRunMode::Training)
	{
		// Rewards/completions of the last step, resets, then observe -> act.
		Trainer->RunTraining(TrainingSettings, TrainingGameSettings, /*bResetAgentsOnBegin*/ true);
	}
	else
	{
		Policy->RunInference();
	}
}

void ALearningManager::UpdateInferenceTargets()
{
	const FBox& Arena = Scenario->GetArenaBounds();

	for (const TWeakObjectPtr<AUAVActor>& WeakUAV : RegisteredUAVs)
	{
		AUAVActor* UAV = WeakUAV.Get();
		if (UAV == nullptr)
		{
			continue;
		}

		const FAgentStateSnapshot State = UAV->GetAgentState();
		if (!State.bValid)
		{
			continue;
		}

		// Crash or leaving the arena: start a new episode, as in training.
		const bool bOutOfBounds = Arena.IsValid && !Arena.IsInsideOrOn(State.Body.PositionCm);
		if (UAV->HasCrashed() || UAV->HasStructuralFailure() || bOutOfBounds)
		{
			Scenario->ResetAgent(*UAV, UAV->GetAgentId());
			continue;
		}

		// Hit: keep flying and get the next target. Checked every frame; at 60 fps the UAV
		// moves less than 2 m per frame, well inside the capture radius.
		const IUAVTarget* Target = UAV->GetCurrentTarget();
		if ((Target != nullptr) && Target->IsTargetActive())
		{
			const float DistanceCm = FVector::Dist(Target->GetTargetWorldLocation(), State.Body.PositionCm);
			if (DistanceCm <= Target->GetCaptureRadius())
			{
				Scenario->RetargetAgent(*UAV, UAV->GetAgentId());
			}
		}
	}
}

void ALearningManager::DrawTargetDebug()
{
	UWorld* World = GetWorld();
	if (World == nullptr)
	{
		return;
	}

	// The UAV the camera currently follows, if any.
	const APlayerController* PC = UGameplayStatics::GetPlayerController(this, 0);
	const AActor* ViewTarget = (PC != nullptr) ? PC->GetViewTarget() : nullptr;

	// Negative lifetime = this frame only: no ghost lines behind a moving UAV.
	const float LifeTime = -1.f;

	for (const TWeakObjectPtr<AUAVActor>& WeakUAV : RegisteredUAVs)
	{
		const AUAVActor* UAV = WeakUAV.Get();
		if (UAV == nullptr)
		{
			continue;
		}

		const IUAVTarget* Target = UAV->GetCurrentTarget();
		if ((Target == nullptr) || !Target->IsTargetActive())
		{
			continue;
		}

		const bool bFollowed = (UAV == ViewTarget);
		const FVector UAVLocation = UAV->GetActorLocation();
		const FVector To = Target->GetTargetWorldLocation();
		const float RadiusCm = Target->GetCaptureRadius();

		const FVector From = UAVLocation;

		DrawDebugLine(World, From, To, FColor::Yellow, false, LifeTime, 0, 0.f);
		DrawDebugSphere(World, To, RadiusCm, 12, FColor::Red, false, LifeTime, 0, 0.f);
		DrawDebugString(World, To + FVector(0.0, 0.0, RadiusCm * 2.0),
			FString::Printf(TEXT("Agent %d | %.0f m"), UAV->GetAgentId(), FVector::Dist(UAVLocation, To) / 100.0),
			nullptr, FColor::White, 0.f); // 0 = one frame for strings

		DrawDebugLine(World, To, To - FVector(0.0, 0.0, 100000.0), FColor::Red, false, LifeTime, 0, 0.f);
		if (!bFollowed)
		{
			DrawDebugLine(World, UAVLocation, UAVLocation - FVector(0.0, 0.0, 100000.0), FColor::Cyan, false, LifeTime, 0, 0.f);
		}
	}
}