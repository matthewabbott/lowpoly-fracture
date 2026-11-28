// SPDX-License-Identifier: MIT
// A minimal thread pool with a blocking parallel-for. Work items are handed out one at a time under a lock, so
// it suits coarse items (a whole piece's fracture). Results must not depend on which worker ran an item.

#pragma once

#include <stdbool.h>

typedef struct lpTaskPool lpTaskPool;

#define LP_MAX_WORKERS 32

// workerCount includes the calling thread; 1 creates no threads.
lpTaskPool* lpTaskPool_Create( int workerCount );
void lpTaskPool_Destroy( lpTaskPool* pool );

typedef void lpTaskFcn( int index, void* context );

// Runs fcn(i) for i in [0, count) across the pool and the caller, and returns when all are done.
void lpTaskPool_ParallelFor( lpTaskPool* pool, int count, lpTaskFcn* fcn, void* context );

// The same for items that need room of their own: each also gets the worker that runs it (0, the caller, to the worker
// count less one), so a caller can keep scratch memory per worker. Which worker runs an item is up to the scheduler:
// what an item computes must not depend on it, nor on what its scratch held before.
typedef void lpTaskWorkerFcn( int index, int worker, void* context );
void lpTaskPool_ParallelForWorkers( lpTaskPool* pool, int count, lpTaskWorkerFcn* fcn, void* context );

// Workers including the caller (1 for no pool)
int lpTaskPool_WorkerCount( const lpTaskPool* pool );

// Floating-point control words the pool's threads found changed and put back (lpFpGuard), since the pool was made
int lpTaskPool_FpRepairs( lpTaskPool* pool );
