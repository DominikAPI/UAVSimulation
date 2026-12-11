// LearningManager.h
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "LearningAgentsCommunicator.h"
#include "LearningAgentsCritic.h"
#include "LearningAgentsPolicy.h"
#include "LearningAgentsPPOTrainer.h"

#include "LearningManager.generated.h"

class USceneComponent;
class ULearningAgentsManager;
class ULearningAgentsNeuralNetwork;
class UUAVInteractor;
class UUAVTrainingEnvironment;
class UUAVScenarioComponent;
class AUAVActor;

UENUM(BlueprintType)
enum class ELearningRunMode : uint8
{
	Training,
	Inference
};

UCLASS()
class UAVSIMULATION_API ALearningManager : public AActor
{
	GENERATED_BODY()

public:
	ALearningManager();

	virtual void Tick(float DeltaTime) override;

	// Adds a UAV as a learning agent. Safe to call twice; also used for runtime-spawned UAVs.
	void RegisterAgent(AUAVActor* Agent);

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly)
	TObjectPtr<USceneComponent> SceneRoot;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly)
	TObjectPtr<ULearningAgentsManager> Manager;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly)
	TObjectPtr<UUAVScenarioComponent> Scenario;

protected:
	virtual void BeginPlay() override;

	// ---- General ----
	UPROPERTY(EditAnywhere, Category = "Learning")
	ELearningRunMode RunMode = ELearningRunMode::Training;

	UPROPERTY(EditAnywhere, Category = "Learning", meta = (ClampMin = 1))
	int32 MaxAgentNumber = 32;

	// Time between agent decisions, in seconds of simulation time.
	UPROPERTY(EditAnywhere, Category = "Learning", meta = (ClampMin = 0.01))
	float DecisionInterval = 0.1f;

	// Inference only: true = scenario spawns, false = editor placement (demo).
	UPROPERTY(EditAnywhere, Category = "Learning")
	bool bInferenceUsesScenario = true;

	UPROPERTY(EditAnywhere, Category = "Learning")
	int32 Seed = 1234;

	// ---- Networks (data assets created in the editor) ----
	UPROPERTY(EditAnywhere, Category = "Learning|Networks")
	TObjectPtr<ULearningAgentsNeuralNetwork> EncoderNetwork;

	UPROPERTY(EditAnywhere, Category = "Learning|Networks")
	TObjectPtr<ULearningAgentsNeuralNetwork> PolicyNetwork;

	UPROPERTY(EditAnywhere, Category = "Learning|Networks")
	TObjectPtr<ULearningAgentsNeuralNetwork> DecoderNetwork;

	UPROPERTY(EditAnywhere, Category = "Learning|Networks")
	TObjectPtr<ULearningAgentsNeuralNetwork> CriticNetwork;

	// Optional: load all four networks from training snapshots (same iteration).
	// Leave empty to use the network assets as they are.
	UPROPERTY(EditAnywhere, Category = "Learning|Snapshots", meta = (FilePathFilter = "bin"))
	FFilePath PolicySnapshot;

	UPROPERTY(EditAnywhere, Category = "Learning|Snapshots", meta = (FilePathFilter = "bin"))
	FFilePath CriticSnapshot;

	UPROPERTY(EditAnywhere, Category = "Learning|Snapshots", meta = (FilePathFilter = "bin"))
	FFilePath EncoderSnapshot;

	UPROPERTY(EditAnywhere, Category = "Learning|Snapshots", meta = (FilePathFilter = "bin"))
	FFilePath DecoderSnapshot;

	// Training only. True = start from scratch, false = continue from the assets
	// (e.g. the next curriculum stage starting from the previous stage's policy).
	UPROPERTY(EditAnywhere, Category = "Learning|Networks")
	bool bReinitializeNetworks = true;

	// ---- Settings ----
	UPROPERTY(EditAnywhere, Category = "Learning|Settings")
	FLearningAgentsPolicySettings PolicySettings;

	UPROPERTY(EditAnywhere, Category = "Learning|Settings")
	FLearningAgentsCriticSettings CriticSettings;

	UPROPERTY(EditAnywhere, Category = "Learning|Settings")
	FLearningAgentsPPOTrainerSettings TrainerSettings;

	UPROPERTY(EditAnywhere, Category = "Learning|Settings")
	FLearningAgentsPPOTrainingSettings TrainingSettings;

	UPROPERTY(EditAnywhere, Category = "Learning|Settings")
	FLearningAgentsTrainingGameSettings TrainingGameSettings;

	UPROPERTY(EditAnywhere, Category = "Learning|Settings")
	FLearningAgentsTrainerProcessSettings TrainerProcessSettings;

	UPROPERTY(EditAnywhere, Category = "Learning|Settings")
	FLearningAgentsSharedMemoryCommunicatorSettings SharedMemorySettings;

	UPROPERTY(EditAnywhere, Category = "Learning|Debug")
	bool bDrawTargetDebug = true;

private:
	bool SetupLearning();
	bool SetupTraining(ULearningAgentsManager* ManagerPtr, ULearningAgentsInteractor* InteractorPtr);
	void CollectAgents();
	void ResetAllAgentsForInference();
	void UpdateInferenceTargets();
	void DrawTargetDebug();

	UPROPERTY()
	TObjectPtr<UUAVInteractor> Interactor;

	UPROPERTY()
	TObjectPtr<ULearningAgentsPolicy> Policy;

	UPROPERTY()
	TObjectPtr<ULearningAgentsCritic> Critic;

	UPROPERTY()
	TObjectPtr<UUAVTrainingEnvironment> Environment;

	UPROPERTY()
	TObjectPtr<ULearningAgentsPPOTrainer> Trainer;

	UPROPERTY()
	TArray<TWeakObjectPtr<AUAVActor>> RegisteredUAVs;

	float DecisionAccumulator = 0.f;
	bool bLearningReady = false;
	bool bInitialResetDone = false;

	int32 DebugLogCounter = 0;
	int32 NoTargetCount = 0;
	int32 InactiveCount = 0;
};