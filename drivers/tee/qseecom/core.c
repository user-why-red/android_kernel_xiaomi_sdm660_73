// SPDX-License-Identifier: GPL-2.0-only
/*
 * TEE driver for Qualcomm QSEECOM
 *
 * Gives userspace access to the apps in the secure world, through the client
 * device, and lets it provide the services that these apps need, through the
 * privileged device.
 *
 * Copyright (c) 2026, Santhosh <santhosh.user.why.red@gmail.com>
 */
#include <linux/auxiliary_bus.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/slab.h>

#include "qseecom_tee.h"

static const struct tee_desc qseecom_tee_client_desc = {
	.name = "qseecom-client",
	.ops = &qseecom_tee_client_ops,
	.owner = THIS_MODULE,
};

static const struct tee_desc qseecom_tee_supp_desc = {
	.name = "qseecom-supp",
	.ops = &qseecom_tee_supp_ops,
	.owner = THIS_MODULE,
	.flags = TEE_DESC_PRIVILEGED,
};

static int qseecom_tee_probe(struct auxiliary_device *aux_dev,
			     const struct auxiliary_device_id *id)
{
	struct qseecom_client *client = container_of(aux_dev, struct qseecom_client, aux_dev);
	struct qseecom_tee *qt;
	int ret;

	qt = kzalloc_obj(*qt);
	if (!qt)
		return -ENOMEM;

	qt->qseecom = client->qseecom;
	qt->dma_dev = client->dma_dev;

	/* Calls wait for each other in here, so there can be many at a time. */
	qt->wq = alloc_workqueue("qseecom_tee", WQ_UNBOUND, 0);
	if (!qt->wq) {
		ret = -ENOMEM;
		goto err_free;
	}

	qt->pool = qseecom_tee_pool_alloc(qt->dma_dev);
	if (IS_ERR(qt->pool)) {
		ret = PTR_ERR(qt->pool);
		goto err_destroy_wq;
	}

	qt->teedev = tee_device_alloc(&qseecom_tee_client_desc, &aux_dev->dev, qt->pool, qt);
	if (IS_ERR(qt->teedev)) {
		ret = PTR_ERR(qt->teedev);
		goto err_free_pool;
	}

	qt->supp_teedev = tee_device_alloc(&qseecom_tee_supp_desc, &aux_dev->dev, qt->pool, qt);
	if (IS_ERR(qt->supp_teedev)) {
		ret = PTR_ERR(qt->supp_teedev);
		goto err_unregister_client;
	}

	ret = tee_device_register(qt->teedev);
	if (ret)
		goto err_unregister_supp;

	ret = tee_device_register(qt->supp_teedev);
	if (ret)
		goto err_unregister_supp;

	auxiliary_set_drvdata(aux_dev, qt);

	return 0;

err_unregister_supp:
	tee_device_unregister(qt->supp_teedev);
err_unregister_client:
	tee_device_unregister(qt->teedev);
err_free_pool:
	tee_shm_pool_free(qt->pool);
err_destroy_wq:
	destroy_workqueue(qt->wq);
err_free:
	kfree(qt);
	return ret;
}

static void qseecom_tee_remove(struct auxiliary_device *aux_dev)
{
	struct qseecom_tee *qt = auxiliary_get_drvdata(aux_dev);

	/* These wait until all files are closed and all shared memory is freed. */
	tee_device_unregister(qt->teedev);
	tee_device_unregister(qt->supp_teedev);

	/* Apps may still be on their way out. */
	destroy_workqueue(qt->wq);
	tee_shm_pool_free(qt->pool);
	kfree(qt);
}

static const struct auxiliary_device_id qseecom_tee_id_table[] = {
	{ .name = "qcom_qseecom.tee" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, qseecom_tee_id_table);

static struct auxiliary_driver qseecom_tee_driver = {
	.probe = qseecom_tee_probe,
	.remove = qseecom_tee_remove,
	.id_table = qseecom_tee_id_table,
};
module_auxiliary_driver(qseecom_tee_driver);

MODULE_AUTHOR("Santhosh <santhosh.user.why.red@gmail.com>");
MODULE_DESCRIPTION("TEE driver for Qualcomm QSEECOM");
MODULE_LICENSE("GPL");
