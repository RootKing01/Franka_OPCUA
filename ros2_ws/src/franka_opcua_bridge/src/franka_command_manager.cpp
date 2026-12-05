#include "franka_opcua_bridge/commands/franka_command_manager.hpp"
#include <stdexcept>
#include <utility>

namespace franka_opcua_bridge
{


FrankaCommandManager::FrankaCommandManager(std::size_t capacity)
: capacity_(capacity),
  shutdown_requested_(false)
{
  if (capacity_ == 0) {
    throw std::invalid_argument("Command queue capacity must be greater than zero");
  }

}

bool FrankaCommandManager::enqueue(FrankaRobotCommand command)
{

  std::lock_guard<std::mutex> lock(mutex_);

  if (shutdown_requested_) {return false;}

  if (command_queue.size() >= capacity_) {return false;}

  command_queue.push(std::move(command));

  condition_.notify_one();

  return true;

}

bool FrankaCommandManager::enqueuePriority(FrankaRobotCommand command)
{

  std::lock_guard<std::mutex> lock(mutex_);

  if (shutdown_requested_) {return false;}

  if (priority_queue.size() >= capacity_) {return false;}

  priority_queue.push(std::move(command));

  condition_.notify_one();

  return true;

}


//Interrompe il consumo normale durante lo shutdown
std::optional<FrankaRobotCommand> FrankaCommandManager::waitAndPop()
{

  std::unique_lock<std::mutex> lock(mutex_);

  condition_.wait(
    lock, [this] {
      return !command_queue.empty() || !priority_queue.empty() || pending_stop_.has_value() || shutdown_requested_;
    });

  if (shutdown_requested_) {return std::nullopt;}

  if(pending_stop_.has_value()){
    auto stop_command = std::move(*pending_stop_);
    pending_stop_.reset();
    return stop_command;
  }

  if (!priority_queue.empty()) {
    FrankaRobotCommand command = std::move(priority_queue.front());
    priority_queue.pop();

    return command;
  }

  FrankaRobotCommand command = std::move(command_queue.front());
  command_queue.pop();

  return command;

}

//Permette di recuperare i comandi pendenti per marcarli come CANCELLED
std::optional<FrankaRobotCommand> FrankaCommandManager::tryPop()
{

  std::lock_guard<std::mutex> lock(mutex_);

  if(pending_stop_.has_value()){
    auto stop_command = std::move(*pending_stop_);
    pending_stop_.reset();
    return stop_command;
  }

  if (!priority_queue.empty()) {
    auto command = std::move(priority_queue.front());
    priority_queue.pop();

    return command;
  }

  if (!command_queue.empty()) {
    auto command = std::move(command_queue.front());
    command_queue.pop();

    return command;
  }

  return std::nullopt;

}

std::optional<FrankaRobotCommand> FrankaCommandManager::tryPopPriority()
{
  std::lock_guard<std::mutex> lock(mutex_);

   if (pending_stop_.has_value()){

    auto stop_command = std::move(*pending_stop_);
    pending_stop_.reset();
    return stop_command;
  }


  if (priority_queue.empty()) {
    return std::nullopt;
  }

  FrankaRobotCommand command = std::move(priority_queue.front());
  priority_queue.pop();

  return command;
}

std::optional<std::vector<FrankaRobotCommand>> FrankaCommandManager::enqueueStop(
  FrankaRobotCommand stop_command)
{

  std::lock_guard<std::mutex> lock(mutex_);

  if (shutdown_requested_) {return std::nullopt;}

  if (pending_stop_.has_value()){
    return std::nullopt;
  }

  std::vector<FrankaRobotCommand> cancelled;
  while (!command_queue.empty()) {

    cancelled.push_back(std::move(command_queue.front()));
    command_queue.pop();
  }

  while (!priority_queue.empty()) {

    cancelled.push_back(std::move(priority_queue.front()));
    priority_queue.pop();
  }

  pending_stop_ = std::move(stop_command);
 
  condition_.notify_one();

  return cancelled;

}


void FrankaCommandManager::shutdown()
{

  std::lock_guard<std::mutex> lock(mutex_);

  shutdown_requested_ = true;

  condition_.notify_all();
}

bool FrankaCommandManager::isShutdown() const
{

  std::lock_guard<std::mutex> lock(mutex_);

  return shutdown_requested_;
}


//Utili per test futuri e diagnostica

std::size_t FrankaCommandManager::size() const
{

  std::lock_guard<std::mutex> lock(mutex_);

  return command_queue.size();

}

std::size_t FrankaCommandManager::prioritySize() const
{

  std::lock_guard<std::mutex> lock(mutex_);

  return priority_queue.size() + (pending_stop_.has_value() ? 1 : 0);

}

bool FrankaCommandManager::empty() const
{

  std::lock_guard<std::mutex> lock(mutex_);

  if (command_queue.size() == 0) {return true;}

  return false;
}

bool FrankaCommandManager::priorityEmpty() const
{

  std::lock_guard<std::mutex> lock(mutex_);

  return priority_queue.empty() && !pending_stop_.has_value();
}

}
