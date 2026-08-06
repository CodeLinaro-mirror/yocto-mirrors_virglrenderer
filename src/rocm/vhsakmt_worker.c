/*
 * Copyright 2025 Advanced Micro Devices, Inc.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 */

#include "vhsakmt_worker.h"

#include <pthread.h>
#include <stdlib.h>

#include "util/list.h"

struct vhsakmt_worker_job {
   struct list_head node;
   void (*fn)(void *arg);
   void *arg;
};

static pthread_mutex_t worker_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t worker_cond = PTHREAD_COND_INITIALIZER;
static struct list_head worker_list;
static bool worker_ready;
static unsigned worker_pending;

static void *
vhsakmt_worker_main(void *arg)
{
   (void)arg;

   for (;;) {
      struct vhsakmt_worker_job *job;

      pthread_mutex_lock(&worker_lock);
      while (list_is_empty(&worker_list))
         pthread_cond_wait(&worker_cond, &worker_lock);
      job = list_first_entry(&worker_list, struct vhsakmt_worker_job, node);
      list_del(&job->node);
      pthread_mutex_unlock(&worker_lock);

      job->fn(job->arg);

      pthread_mutex_lock(&worker_lock);
      worker_pending--;
      pthread_cond_broadcast(&worker_cond);
      pthread_mutex_unlock(&worker_lock);
      free(job);
   }
   return NULL;
}

bool
vhsakmt_worker_enqueue(void (*fn)(void *arg), void *arg)
{
   struct vhsakmt_worker_job *job;

   if (!fn)
      return false;

   job = malloc(sizeof(*job));
   if (!job)
      return false;
   job->fn = fn;
   job->arg = arg;

   pthread_mutex_lock(&worker_lock);
   if (!worker_ready) {
      pthread_t t;

      list_inithead(&worker_list);
      if (pthread_create(&t, NULL, vhsakmt_worker_main, NULL) != 0) {
         pthread_mutex_unlock(&worker_lock);
         free(job);
         return false;
      }
      pthread_detach(t);
      worker_ready = true;
   }
   list_addtail(&job->node, &worker_list);
   worker_pending++;
   pthread_cond_signal(&worker_cond);
   pthread_mutex_unlock(&worker_lock);
   return true;
}

void
vhsakmt_worker_drain(void)
{
   pthread_mutex_lock(&worker_lock);
   while (worker_pending > 0)
      pthread_cond_wait(&worker_cond, &worker_lock);
   pthread_mutex_unlock(&worker_lock);
}
