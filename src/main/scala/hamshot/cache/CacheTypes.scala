package hamshot.cache

import chisel3._

/** Optional prefetch request. Reserved as a separate port so a prefetcher can be added without reshaping demand paths. */
class CachePrefetchReq extends Bundle {
  val addr = UInt(32.W)
}

/** Simulation-only cache access counters, one pulse per demand lookup. */
class CacheStats extends Bundle {
  val hit  = Bool()
  val miss = Bool()
}

/** Cache maintenance request issued by the core at fence/fence.i. */
class CacheMaintenanceReq extends Bundle {
  val flushD      = Bool()
  val waitIdle    = Bool()
  val invalidateI = Bool()
}

/** Coherence invalidation snoop. The address is line aligned. */
class CacheSnoopReq extends Bundle {
  val addr = UInt(32.W)
}
