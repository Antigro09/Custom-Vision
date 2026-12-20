/* Alternative scheduler for the private CPU detector, included after Pupil's
 * workerpool.h. A single producer builds a list, runs it, then retires it.
 * Count finished tasks, not awakened threads. An unrelated wakeup, a new
 * helper or a slow core cannot finish a phase before its work is done.
 */
#include "zarray.h"

struct tag_job {
    void (*run)(void *);
    void *data;
};

struct workerpool {
    zarray_t *jobs;
    pthread_t *helpers;
    int created;
    pthread_mutex_t lock;
    pthread_cond_t work, done;
    int next, limit, remaining, closing;
};

/* Enter and leave holding the lock. No pointer into jobs outlives a call. */
static void consume_jobs(workerpool_t *p)
{
    while (p->next < p->limit) {
        struct tag_job job;
        zarray_get(p->jobs, p->next, &job);
        ++p->next;
        pthread_mutex_unlock(&p->lock);
        job.run(job.data);
        pthread_mutex_lock(&p->lock);
        if (--p->remaining == 0)
            pthread_cond_signal(&p->done);
    }
}

static void *tag_worker(void *arg)
{
    workerpool_t *p = arg;
    pthread_mutex_lock(&p->lock);
    for (;;) {
        while (!p->closing && p->next == p->limit)
            pthread_cond_wait(&p->work, &p->lock);
        if (p->closing)
            break;
        consume_jobs(p);
    }
    pthread_mutex_unlock(&p->lock);
    return NULL;
}

workerpool_t *workerpool_create(int threads)
{
    workerpool_t *p = calloc(1, sizeof(*p));
    if (!p) return NULL;
    p->jobs = zarray_create(sizeof(struct tag_job));
    pthread_mutex_init(&p->lock, NULL);
    pthread_cond_init(&p->work, NULL);
    pthread_cond_init(&p->done, NULL);
    // Include the submitting thread in the budget. On resource exhaustion,
    // keep running with the helpers we actually managed to start.
    if (threads > 1) {
        p->helpers = calloc(threads - 1, sizeof(*p->helpers));
        while (p->helpers && p->created < threads - 1) {
            if (pthread_create(&p->helpers[p->created], NULL, tag_worker, p))
                break;
            ++p->created;
        }
    }
    return p;
}

int workerpool_get_nthreads(workerpool_t *p)
{
    return p->created + 1;
}

void workerpool_add_task(workerpool_t *p, void (*run)(void *), void *data)
{
    struct tag_job job = {run, data};
    zarray_add(p->jobs, &job);
}

void workerpool_run_single(workerpool_t *p)
{
    for (int i = 0; i < zarray_size(p->jobs); ++i) {
        struct tag_job job;
        zarray_get(p->jobs, i, &job);
        job.run(job.data);
    }
    zarray_clear(p->jobs);
}

void workerpool_run(workerpool_t *p)
{
    int n = zarray_size(p->jobs);
    if (!p->created || n < 2) {
        workerpool_run_single(p);
        return;
    }
    pthread_mutex_lock(&p->lock);
    p->next = 0;
    p->limit = p->remaining = n;
    pthread_cond_broadcast(&p->work);
    consume_jobs(p);
    while (p->remaining)
        pthread_cond_wait(&p->done, &p->lock);
    p->next = p->limit = 0;
    zarray_clear(p->jobs);
    pthread_mutex_unlock(&p->lock);
}

void workerpool_destroy(workerpool_t *p)
{
    if (!p) return;
    pthread_mutex_lock(&p->lock);
    p->closing = 1;
    pthread_cond_broadcast(&p->work);
    pthread_mutex_unlock(&p->lock);
    for (int i = 0; i < p->created; ++i)
        pthread_join(p->helpers[i], NULL);
    pthread_cond_destroy(&p->work);
    pthread_cond_destroy(&p->done);
    pthread_mutex_destroy(&p->lock);
    zarray_destroy(p->jobs);
    free(p->helpers);
    free(p);
}
