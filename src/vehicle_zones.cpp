// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// Zone sets (6.4.2), zone/edge requests and the responses topic (6.4.3, 6.6.10, 6.9).
#include <algorithm>

#include "vda5050/timestamp.hpp"
#include "vehicle_core.hpp"

namespace vda5050::detail {
namespace {

ErrorReference ref(std::string key, std::string value) {
  return ErrorReference{std::move(key), std::move(value)};
}

const std::string& request_id(const StoredRequest& r) {
  return r.is_zone ? r.zone.requestId : r.edge.requestId;
}

RequestStatus& request_status(StoredRequest& r) {
  return r.is_zone ? r.zone.requestStatus : r.edge.requestStatus;
}

std::string loss_key(const std::string& id) { return "request-loss:" + id; }

}  // namespace

bool VehicleCore::zones_supported() const {
  const auto& z = config_.factsheet.typeSpecification.supportedZones;
  return z && !z->empty();
}

void VehicleCore::notify_zone_sets() {
  if (!zone_sets_callback) return;
  std::vector<std::pair<ZoneSet, ZoneSetStatus>> all;
  for (const auto& [id, zs] : zone_sets_) all.push_back(zs);
  zone_sets_callback(all);
}

void VehicleCore::handle_zone_set(const std::string& payload) {
  if (!zones_supported()) return;
  ZoneSetMessage msg;
  try {
    msg = parse<ZoneSetMessage>(payload);
  } catch (const ParseError& e) {
    log(std::string("zoneSet message rejected: ") + e.what());
    return;
  }
  const std::string id = msg.zoneSet.zoneSetId;
  if (zone_sets_.count(id)) {
    // Section 6.4.2: keep the old one, report DUPLICATE_ZONE_SET for a while.
    Error e;
    e.errorType = "DUPLICATE_ZONE_SET";
    e.errorLevel = ErrorLevel::Warning;
    e.errorReferences = std::vector<ErrorReference>{ref("zoneSetId", id)};
    add_error(std::move(e), ErrorScope::Timed, "DUPLICATE_ZONE_SET:" + id,
              config_.duplicateZoneSetErrorDuration);
    return;
  }
  // A newly added zone set is always DISABLED until enableZoneSet.
  zone_sets_[id] = {std::move(msg.zoneSet), ZoneSetStatus::Disabled};
  log("zone set " + id + " stored (DISABLED)");
  dirty_ = true;
  notify_zone_sets();
}

void VehicleCore::notify_request(const StoredRequest& r, bool removed, const std::string& reason) {
  if (!request_callback) return;
  RequestUpdate u;
  u.requestId = request_id(r);
  u.requestType = r.is_zone ? r.zone.requestType : RequestType::Corridor;
  if (!removed) u.status = r.is_zone ? r.zone.requestStatus : r.edge.requestStatus;
  u.removed = removed;
  u.leaseExpiry = r.lease_text;
  u.reason = reason;
  request_callback(u);
}

void VehicleCore::on_request_zone(std::string id, std::string zoneSetId, std::string zoneId,
                                  std::optional<Trajectory> trajectory) {
  StoredRequest r;
  r.is_zone = true;
  r.zone.requestId = id;
  r.zone.requestType = trajectory ? RequestType::Replanning : RequestType::Access;
  r.zone.zoneId = zoneId;
  r.zone.zoneSetId = zoneSetId;
  r.zone.requestStatus = RequestStatus::Requested;
  r.zone.trajectory = std::move(trajectory);
  // Requests only for zones of enabled zone sets; none in INTERVENED etc. (6.4.3, table 10).
  auto it = zone_sets_.find(zoneSetId);
  if (it == zone_sets_.end() || it->second.second != ZoneSetStatus::Enabled) {
    notify_request(r, true, "zone set not enabled");
    return;
  }
  if (!mode_allows_driving()) {
    notify_request(r, true, "operating mode does not allow zone requests");
    return;
  }
  requests_.push_back(std::move(r));
  dirty_ = true;
  notify_request(requests_.back(), false, "requested");
}

void VehicleCore::on_request_corridor(std::string id, std::string edgeId, std::uint32_t seq) {
  StoredRequest r;
  r.is_zone = false;
  r.edge.requestId = id;
  r.edge.requestType = RequestType::Corridor;
  r.edge.edgeId = edgeId;
  r.edge.sequenceId = seq;
  r.edge.requestStatus = RequestStatus::Requested;
  // Only for edges of the current base (6.6.10).
  const Edge* e = find_edge(edgeId, seq);
  if (!e || !e->released) {
    notify_request(r, true, "edge is not part of the base");
    return;
  }
  requests_.push_back(std::move(r));
  dirty_ = true;
  notify_request(requests_.back(), false, "requested");
}

const Edge* VehicleCore::find_edge(const std::string& edgeId, std::uint32_t seq) const {
  for (const auto& e : edges_) {
    if (e.edgeId == edgeId && e.sequenceId == seq) return &e;
  }
  return nullptr;
}

void VehicleCore::on_request_in_use(const std::string& id) {
  for (auto& r : requests_) {
    if (request_id(r) == id) r.in_use = true;
  }
}

void VehicleCore::on_release_request(const std::string& id) {
  remove_request(id, "released by robot");
}

void VehicleCore::remove_request(const std::string& id, const std::string& reason) {
  for (auto it = requests_.begin(); it != requests_.end(); ++it) {
    if (request_id(*it) == id) {
      StoredRequest r = *it;
      requests_.erase(it);
      clear_error_key(loss_key(id));
      dirty_ = true;
      notify_request(r, true, reason);
      return;
    }
  }
}

void VehicleCore::remove_all_requests(bool zone_only, const std::string& reason) {
  std::vector<std::string> ids;
  for (const auto& r : requests_) {
    if (!zone_only || r.is_zone) ids.push_back(request_id(r));
  }
  for (const auto& id : ids) remove_request(id, reason);
}

std::optional<ZoneReleaseLossBehavior> VehicleCore::zone_loss_behavior(const ZoneRequest& r) const {
  auto it = zone_sets_.find(r.zoneSetId);
  if (it == zone_sets_.end()) return std::nullopt;
  for (const auto& z : it->second.first.zones) {
    if (z.zoneId == r.zoneId && z.zoneType == ZoneType::Release) return z.releaseLossBehavior;
  }
  return std::nullopt;
}

void VehicleCore::lose_release(StoredRequest& r, RequestStatus status) {
  const std::string id = request_id(r);
  if (!r.in_use) {
    // Not entered / not deviating yet: drop the request (6.4.3, 6.9).
    remove_request(id, status == RequestStatus::Expired ? "lease expired before use"
                                                        : "revoked before use");
    return;
  }
  request_status(r) = status;
  Error e;
  if (r.is_zone) {
    // RELEASE: releaseLossBehavior (default STOP). REPLANNING: stop (6.4.3).
    auto behavior = r.zone.requestType == RequestType::Access ? zone_loss_behavior(r.zone)
                                                              : std::nullopt;
    const bool stop = !behavior || *behavior == ZoneReleaseLossBehavior::Stop;
    e.errorType = stop ? "ZONE_RELEASE_LOST" : "ZONE_RELEASE_LOSS_HANDLING";
    e.errorLevel = stop ? ErrorLevel::Critical : ErrorLevel::Warning;
    e.errorReferences = std::vector<ErrorReference>{ref("zoneId", r.zone.zoneId),
                                                    ref("requestId", id)};
  } else {
    const Edge* edge = find_edge(r.edge.edgeId, r.edge.sequenceId);
    std::optional<CorridorReleaseLossBehavior> behavior;
    if (edge && edge->corridor) behavior = edge->corridor->releaseLossBehavior;
    const bool stop = !behavior || *behavior == CorridorReleaseLossBehavior::Stop;
    e.errorType = stop ? "CORRIDOR_RELEASE_LOST" : "CORRIDOR_RELEASE_LOSS_HANDLING";
    e.errorLevel = stop ? ErrorLevel::Critical : ErrorLevel::Warning;
    e.errorReferences = std::vector<ErrorReference>{
        ref("edgeId", r.edge.edgeId), ref("sequenceId", std::to_string(r.edge.sequenceId)),
        ref("requestId", id)};
  }
  add_error(std::move(e), ErrorScope::Internal, loss_key(id));
  dirty_ = true;
  notify_request(r, false, status == RequestStatus::Expired ? "lease expired" : "revoked");
}

void VehicleCore::handle_responses(const std::string& payload) {
  Responses msg;
  try {
    msg = parse<Responses>(payload);
  } catch (const ParseError& e) {
    log(std::string("responses message rejected: ") + e.what());
    return;
  }
  for (const auto& resp : msg.responses) {
    auto it = std::find_if(requests_.begin(), requests_.end(), [&resp](const StoredRequest& r) {
      return request_id(r) == resp.requestId;
    });
    if (it == requests_.end()) {
      log("response for unknown request " + resp.requestId + " ignored");
      continue;
    }
    StoredRequest& r = *it;
    switch (resp.grantType) {
      case GrantType::Granted: {
        request_status(r) = RequestStatus::Granted;
        r.lease_text = resp.leaseExpiry;
        r.lease.reset();
        if (resp.leaseExpiry) r.lease = parse_timestamp(*resp.leaseExpiry);
        clear_error_key(loss_key(resp.requestId));
        dirty_ = true;
        notify_request(r, false, "granted");
        break;
      }
      case GrantType::Queued:
        request_status(r) = RequestStatus::Queued;
        dirty_ = true;
        notify_request(r, false, "queued");
        break;
      case GrantType::Rejected:
        remove_request(resp.requestId, "rejected");
        break;
      case GrantType::Revoked:
        lose_release(r, RequestStatus::Revoked);
        break;
    }
  }
  advance();
}

void VehicleCore::check_leases() {
  if (requests_.empty()) return;
  const auto now = std::chrono::system_clock::now();
  std::vector<std::string> expired;
  for (const auto& r : requests_) {
    const bool granted = r.is_zone ? r.zone.requestStatus == RequestStatus::Granted
                                   : r.edge.requestStatus == RequestStatus::Granted;
    if (granted && r.lease && now >= *r.lease) expired.push_back(request_id(r));
  }
  for (const auto& id : expired) {
    for (auto& r : requests_) {
      if (request_id(r) == id) {
        lose_release(r, RequestStatus::Expired);
        break;
      }
    }
  }
}

}  // namespace vda5050::detail
