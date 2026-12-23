// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Sahara protocol client over MHI channels.
 *
 * Some Qualcomm modems (for example the SDX55M used on the Xiaomi lmi) have no
 * storage of their own: after the boot ROM has been fed the secondary boot
 * loader through BHI, the SBL switches its execution environment to SBL and
 * waits for the host to download the rest of the firmware (AMSS and friends)
 * using the Sahara protocol on the MHI SAHARA channels.
 *
 * This driver implements the host side of that protocol.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/jiffies.h>
#include <linux/mhi.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#define SAHARA_HELLO_CMD		0x01
#define SAHARA_HELLO_RESP_CMD		0x02
#define SAHARA_READ_DATA_CMD		0x03
#define SAHARA_END_OF_IMAGE_CMD		0x04
#define SAHARA_DONE_CMD			0x05
#define SAHARA_DONE_RESP_CMD		0x06
#define SAHARA_RESET_CMD		0x07
#define SAHARA_RESET_RESP_CMD		0x08
#define SAHARA_READ_DATA64_CMD		0x12

#define SAHARA_HELLO_LENGTH		0x30
#define SAHARA_READ_DATA_LENGTH		0x14
#define SAHARA_END_OF_IMAGE_LENGTH	0x10
#define SAHARA_DONE_LENGTH		0x08
#define SAHARA_RESET_LENGTH		0x08

#define SAHARA_MODE_IMAGE_TX_PENDING	0x0
#define SAHARA_MODE_IMAGE_TX_COMPLETE	0x1

#define SAHARA_VERSION			2
#define SAHARA_SUCCESS			0
#define SAHARA_IMAGE_ID_NONE		U32_MAX

/* DL receive buffer size */
#define SAHARA_RX_BUF_SIZE		0x8000
#define SAHARA_RX_BUFS			4
/* Size of a single host -> device chunk */
#define SAHARA_CHUNK_SIZE		0x8000
#define SAHARA_MAX_CHUNKS		32
#define SAHARA_CTL_BUF_SIZE		0x400

#define SAHARA_POLL_INTERVAL_MS		10
#define SAHARA_POLL_IDLE_MS		200
#define SAHARA_HELLO_INTERVAL_MS	500

struct sahara_packet {
	__le32 cmd;
	__le32 length;
	union {
		struct {
			__le32 version;
			__le32 version_compat;
			__le32 max_length;
			__le32 mode;
		} hello;
		struct {
			__le32 version;
			__le32 version_compat;
			__le32 status;
			__le32 mode;
		} hello_resp;
		struct {
			__le32 image;
			__le32 offset;
			__le32 length;
		} read_data;
		struct {
			__le32 image;
			__le64 offset;
			__le64 length;
		} read_data64;
		struct {
			__le32 image;
			__le32 status;
		} end_of_image;
	};
};

struct mhi_sahara {
	struct mhi_device *mhi_dev;
	struct work_struct rx_work;
	struct delayed_work poll_work;

	const struct firmware *firmware;
	u32 active_image_id;

	u8 *rx_buf;
	u8 *pkt;
	size_t rx_size;
	u32 rx_len;

	bool boot_log;
	bool got_data;
	bool read_data_seen;
	bool hello_logged;
	bool reset_sent;
	bool host_hello_sent;
	unsigned long start_jiffies;
	u32 dev_version;
	u32 dev_compat;
	unsigned long last_hello;
	unsigned int hello_retries;

	u8 *ctl_buf;
	u8 *chunk_buf;
	u32 chunk_len;
	u32 max_pkt;
	u32 chunk_index;
	atomic_t chunks_inflight;

	/* Pending READ_DATA request */
	u32 tx_offset;
	u32 tx_left;
	bool tx_pending;

	bool done_seen;
};

/*
 * Image table for the SDX55M firmware container. The SBL asks for images by
 * numeric id; only the modem image is needed on this platform.
 */
static const char * const lmi_sahara_images[] = {
	[1] = "qcom/sdx55m/qdsp6sw.mbn",
};

static int sahara_queue(struct mhi_sahara *sahara, void *buf, size_t len,
			enum mhi_flags flags)
{
	int ret;

	/* Mark the end of the packet for the device as well */
	if (flags & MHI_EOT)
		flags |= MHI_EOB;

	ret = mhi_queue_buf(sahara->mhi_dev, DMA_TO_DEVICE, buf, len, flags);
	if (ret)
		dev_err(&sahara->mhi_dev->dev,
			"failed to queue %zu bytes: %d\n", len, ret);
	else
		atomic_inc(&sahara->chunks_inflight);

	return ret;
}

static void sahara_queue_poll(struct mhi_sahara *sahara, unsigned int ms)
{
	schedule_delayed_work(&sahara->poll_work, msecs_to_jiffies(ms));
}

static void sahara_send_hello_resp(struct mhi_sahara *sahara)
{
	struct sahara_packet *pkt = (struct sahara_packet *)sahara->ctl_buf;

	memset(pkt, 0, SAHARA_CTL_BUF_SIZE);
	pkt->cmd = cpu_to_le32(SAHARA_HELLO_RESP_CMD);
	pkt->length = cpu_to_le32(SAHARA_HELLO_LENGTH);
	pkt->hello_resp.version = cpu_to_le32(sahara->dev_version);
	pkt->hello_resp.version_compat = cpu_to_le32(sahara->dev_compat);
	pkt->hello_resp.status = cpu_to_le32(SAHARA_SUCCESS);
	pkt->hello_resp.mode = cpu_to_le32(SAHARA_MODE_IMAGE_TX_PENDING);

	/*
	 * Send the response with the exact packet length; the device parses the
	 * length field itself.
	 */
	sahara_queue(sahara, pkt, SAHARA_HELLO_LENGTH, MHI_EOT);
}

static void sahara_send_done(struct mhi_sahara *sahara)
{
	struct sahara_packet *pkt = (struct sahara_packet *)sahara->ctl_buf;

	memset(pkt, 0, SAHARA_DONE_LENGTH);
	pkt->cmd = cpu_to_le32(SAHARA_DONE_CMD);
	pkt->length = cpu_to_le32(SAHARA_DONE_LENGTH);

	sahara_queue(sahara, pkt, SAHARA_DONE_LENGTH, MHI_EOT);
}

static void sahara_send_reset(struct mhi_sahara *sahara)
{
	struct sahara_packet *pkt = (struct sahara_packet *)sahara->ctl_buf;

	memset(pkt, 0, SAHARA_CTL_BUF_SIZE);
	pkt->cmd = cpu_to_le32(SAHARA_RESET_CMD);
	pkt->length = cpu_to_le32(SAHARA_RESET_LENGTH);

	sahara_queue(sahara, pkt, SAHARA_RESET_LENGTH, MHI_EOT);
}

static void sahara_send_host_hello(struct mhi_sahara *sahara)
{
	struct sahara_packet *pkt = (struct sahara_packet *)sahara->ctl_buf;

	memset(pkt, 0, SAHARA_CTL_BUF_SIZE);
	pkt->cmd = cpu_to_le32(SAHARA_HELLO_CMD);
	pkt->length = cpu_to_le32(SAHARA_HELLO_LENGTH);
	pkt->hello.version = cpu_to_le32(SAHARA_VERSION);
	pkt->hello.version_compat = cpu_to_le32(1);
	pkt->hello.max_length = cpu_to_le32(sahara->max_pkt);
	pkt->hello.mode = cpu_to_le32(SAHARA_MODE_IMAGE_TX_PENDING);

	sahara_queue(sahara, pkt, SAHARA_HELLO_LENGTH, MHI_EOT);
}

static const char *sahara_image_name(u32 id)
{
	if (id >= ARRAY_SIZE(lmi_sahara_images))
		return NULL;

	return lmi_sahara_images[id];
}

static int sahara_load_image(struct mhi_sahara *sahara, u32 image_id)
{
	const char *name;
	int ret;

	if (sahara->active_image_id == image_id)
		return 0;

	if (sahara->active_image_id != SAHARA_IMAGE_ID_NONE) {
		dev_err(&sahara->mhi_dev->dev,
			"image %u requested while image %u is active\n",
			image_id, sahara->active_image_id);
		return -EBUSY;
	}

	name = sahara_image_name(image_id);
	if (!name) {
		dev_err(&sahara->mhi_dev->dev,
			"no firmware mapped for image id %u\n", image_id);
		return -ENOENT;
	}

	ret = request_firmware(&sahara->firmware, name, &sahara->mhi_dev->dev);
	if (ret) {
		dev_err(&sahara->mhi_dev->dev,
			"failed to request %s: %d\n", name, ret);
		return ret;
	}

	dev_info(&sahara->mhi_dev->dev, "serving image %u from %s (%zu bytes)\n",
		 image_id, name, sahara->firmware->size);
	sahara->active_image_id = image_id;

	return 0;
}

static void sahara_release_image(struct mhi_sahara *sahara)
{
	if (sahara->active_image_id != SAHARA_IMAGE_ID_NONE) {
		release_firmware(sahara->firmware);
		sahara->firmware = NULL;
	}
	sahara->active_image_id = SAHARA_IMAGE_ID_NONE;
}

/* Push pending READ_DATA payload, at most SAHARA_MAX_CHUNKS in flight */
static void sahara_flush_data(struct mhi_sahara *sahara)
{
	struct device *dev = &sahara->mhi_dev->dev;

	while (sahara->tx_pending) {
		size_t len, pad;
		u8 *buf;

		if (atomic_read(&sahara->chunks_inflight) >= SAHARA_MAX_CHUNKS)
			return;

		if (mhi_queue_is_full(sahara->mhi_dev, DMA_TO_DEVICE))
			return;

		if (!sahara->tx_left) {
			sahara->tx_pending = false;
			return;
		}

		len = min_t(u32, sahara->tx_left, sahara->chunk_len);
		pad = ALIGN(len, 4);
		sahara->tx_left -= len;

		buf = sahara->chunk_buf + sahara->chunk_index * SAHARA_CHUNK_SIZE;
		memcpy(buf, sahara->firmware->data + sahara->tx_offset, len);
		if (pad != len)
			memset(buf + len, 0, pad - len);

		sahara->tx_offset += len;

		/* MHI_CHAIN keeps the transfer open until the final chunk */
		if (sahara_queue(sahara, buf, pad,
				 sahara->tx_left ? MHI_CHAIN : MHI_EOT)) {
			sahara->tx_left = 0;
			sahara->tx_pending = false;
			return;
		}

		sahara->chunk_index = (sahara->chunk_index + 1) % SAHARA_MAX_CHUNKS;
		dev_dbg(dev, "sent %zu bytes, %u left\n", len, sahara->tx_left);
	}
}

static void sahara_handle_read_data(struct mhi_sahara *sahara, u32 image_id,
				    u64 offset, u64 length)
{
	struct device *dev = &sahara->mhi_dev->dev;
	int ret;

	dev_info(dev, "READ_DATA image %u offset %llu length %llu\n",
		 image_id, offset, length);

	ret = sahara_load_image(sahara, image_id);
	if (ret) {
		sahara_send_reset(sahara);
		return;
	}

	if (offset + length > sahara->firmware->size) {
		dev_err(dev, "request out of range of %s (%zu bytes)\n",
			sahara_image_name(image_id), sahara->firmware->size);
		sahara_send_reset(sahara);
		return;
	}

	sahara->tx_offset = offset;
	sahara->tx_left = length;
	sahara->tx_pending = true;
	sahara_flush_data(sahara);
}

static void sahara_rx_work(struct work_struct *work)
{
	struct mhi_sahara *sahara = container_of(work, struct mhi_sahara,
						 rx_work);
	struct device *dev = &sahara->mhi_dev->dev;
	struct sahara_packet *pkt = (struct sahara_packet *)sahara->pkt;
	u32 cmd;

	if (sahara->rx_size < 8) {
		dev_warn(dev, "short packet (%zu bytes)\n", sahara->rx_size);
		return;
	}

	cmd = le32_to_cpu(pkt->cmd);
	dev_info(dev, "Sahara rx %zu bytes: %*ph", sahara->rx_size,
		 (int)min_t(size_t, sahara->rx_size, 32), sahara->pkt);
	dev_dbg(dev, "Sahara packet cmd 0x%x length %u\n",
		cmd, le32_to_cpu(pkt->length));

	switch (cmd) {
	case SAHARA_HELLO_CMD:
		sahara->dev_version = le32_to_cpu(pkt->hello.version);
		sahara->dev_compat = le32_to_cpu(pkt->hello.version_compat);
		dev_info(dev,
			 "HELLO: length %u version %u compat %u max_len %u mode %u\n",
			 le32_to_cpu(pkt->length),
			 le32_to_cpu(pkt->hello.version),
			 le32_to_cpu(pkt->hello.version_compat),
			 le32_to_cpu(pkt->hello.max_length),
			 le32_to_cpu(pkt->hello.mode));
		if (le32_to_cpu(pkt->hello.max_length) >= 4) {
			sahara->chunk_len = min_t(u32, SAHARA_CHUNK_SIZE,
					le32_to_cpu(pkt->hello.max_length));
			sahara->max_pkt = clamp_t(u32,
					le32_to_cpu(pkt->hello.max_length),
					SAHARA_HELLO_LENGTH, SAHARA_CTL_BUF_SIZE);
		}
		if (le32_to_cpu(pkt->hello.mode) == SAHARA_MODE_IMAGE_TX_COMPLETE) {
			sahara_send_done(sahara);
			break;
		}
		sahara_send_hello_resp(sahara);
		sahara->last_hello = jiffies;
		break;
	case SAHARA_READ_DATA_CMD:
		sahara->read_data_seen = true;
		if (le32_to_cpu(pkt->length) != SAHARA_READ_DATA_LENGTH) {
			dev_err(dev, "malformed READ_DATA, length %u\n",
				le32_to_cpu(pkt->length));
			break;
		}
		sahara_handle_read_data(sahara,
					le32_to_cpu(pkt->read_data.image),
					le32_to_cpu(pkt->read_data.offset),
					le32_to_cpu(pkt->read_data.length));
		break;
	case SAHARA_READ_DATA64_CMD:
		sahara->read_data_seen = true;
		sahara_handle_read_data(sahara,
					le32_to_cpu(pkt->read_data64.image),
					le64_to_cpu(pkt->read_data64.offset),
					le64_to_cpu(pkt->read_data64.length));
		break;
	case SAHARA_END_OF_IMAGE_CMD:
		dev_info(dev, "END_OF_IMAGE image %u status %u\n",
			 le32_to_cpu(pkt->end_of_image.image),
			 le32_to_cpu(pkt->end_of_image.status));
		sahara_release_image(sahara);
		if (!le32_to_cpu(pkt->end_of_image.status) && !sahara->done_seen) {
			sahara->done_seen = true;
			sahara_send_done(sahara);
		}
		break;
	case SAHARA_DONE_RESP_CMD:
		dev_info(dev, "DONE_RESP received, Sahara transfer complete\n");
		break;
	case SAHARA_RESET_RESP_CMD:
		dev_info(dev, "RESET_RESP received\n");
		break;
	default:
		dev_err(dev, "unknown Sahara command 0x%x\n", cmd);
		break;
	}
}

static void sahara_poll_work(struct work_struct *work)
{
	struct mhi_sahara *sahara = container_of(to_delayed_work(work),
						 struct mhi_sahara, poll_work);

	/*
	 * The SDX55M SBL does not signal its event ring through an MSI on this
	 * platform, so drain the rings from process context.
	 */
	mhi_poll_events(sahara->mhi_dev->mhi_cntrl);
	sahara_flush_data(sahara);

	/*
	 * Keep answering HELLO while the device has not asked for data yet: the
	 * SBL may have missed the first response.
	 */
	if (!sahara->boot_log && !sahara->read_data_seen && !sahara->done_seen &&
	    sahara->hello_retries < 6 &&
	    time_after(jiffies, sahara->last_hello +
		       msecs_to_jiffies(SAHARA_HELLO_INTERVAL_MS))) {
		sahara_send_hello_resp(sahara);
		sahara->last_hello = jiffies;
		if (!(sahara->hello_retries % 10))
			dev_info(&sahara->mhi_dev->dev,
				 "still no READ_DATA (hello resp %u, inflight %d)\n",
				 sahara->hello_retries,
				 atomic_read(&sahara->chunks_inflight));
		sahara->hello_retries++;
	}

	/* If the device gave up on our response, ask it to start over */
	if (!sahara->boot_log && !sahara->read_data_seen && !sahara->reset_sent &&
	    time_after(jiffies, sahara->start_jiffies + msecs_to_jiffies(5000))) {
		dev_info(&sahara->mhi_dev->dev,
			 "no READ_DATA after 5s, sending Sahara RESET\n");
		sahara_send_reset(sahara);
		sahara->reset_sent = true;
	}

	/* Last resort: talk to the device as if it were the client */
	if (!sahara->boot_log && !sahara->read_data_seen && !sahara->host_hello_sent &&
	    time_after(jiffies, sahara->start_jiffies + msecs_to_jiffies(8000))) {
		dev_info(&sahara->mhi_dev->dev,
			 "no READ_DATA after 8s, sending host HELLO\n");
		sahara_send_host_hello(sahara);
		sahara->host_hello_sent = true;
	}

	sahara_queue_poll(sahara, sahara->done_seen ? SAHARA_POLL_IDLE_MS :
						     SAHARA_POLL_INTERVAL_MS);
}

static void sahara_ul_xfer_cb(struct mhi_device *mhi_dev,
			      struct mhi_result *mhi_result)
{
	struct mhi_sahara *sahara = dev_get_drvdata(&mhi_dev->dev);

	if (mhi_result->transaction_status) {
		dev_err(&mhi_dev->dev, "UL transfer failed: %d\n",
			mhi_result->transaction_status);
		return;
	}

	atomic_dec(&sahara->chunks_inflight);
}

static void sahara_dl_xfer_cb(struct mhi_device *mhi_dev,
			      struct mhi_result *mhi_result)
{
	struct mhi_sahara *sahara = dev_get_drvdata(&mhi_dev->dev);

	if (mhi_result->transaction_status) {
		dev_err(&mhi_dev->dev, "DL transfer failed: %d\n",
			mhi_result->transaction_status);
		return;
	}

	if (sahara->boot_log) {
		char line[512];
		size_t i, n = min_t(size_t, mhi_result->bytes_xferd,
				    sizeof(line) - 1);
		u8 *data = mhi_result->buf_addr;

		for (i = 0; i < n; i++)
			line[i] = (data[i] >= 0x20 && data[i] < 0x7f) ||
				  data[i] == '\n' ? data[i] : '.';
		line[n] = '\0';
		dev_info(&mhi_dev->dev, "SBL log: %s", line);

		if (mhi_queue_buf(mhi_dev, DMA_FROM_DEVICE, sahara->rx_buf,
				  sahara->rx_len, MHI_EOT))
			dev_err(&mhi_dev->dev, "failed to requeue SBL log buffer\n");
		return;
	}

	sahara->rx_size = min_t(size_t, mhi_result->bytes_xferd, SAHARA_RX_BUF_SIZE);
	memcpy(sahara->pkt, mhi_result->buf_addr, sahara->rx_size);
	sahara->got_data = true;

	if (mhi_queue_buf(mhi_dev, DMA_FROM_DEVICE, mhi_result->buf_addr,
			  sahara->rx_len, MHI_EOT))
		dev_err(&mhi_dev->dev, "failed to requeue receive buffer\n");

	schedule_work(&sahara->rx_work);
}

static int sahara_probe(struct mhi_device *mhi_dev,
			const struct mhi_device_id *id)
{
	struct device *dev = &mhi_dev->dev;
	struct mhi_sahara *sahara;
	int i, ret;

	sahara = devm_kzalloc(dev, sizeof(*sahara), GFP_KERNEL);
	if (!sahara)
		return -ENOMEM;

	sahara->rx_buf = devm_kzalloc(dev,
				      (size_t)SAHARA_RX_BUF_SIZE * SAHARA_RX_BUFS,
				      GFP_KERNEL);
	if (!sahara->rx_buf)
		return -ENOMEM;

	sahara->pkt = devm_kzalloc(dev, SAHARA_RX_BUF_SIZE, GFP_KERNEL);
	if (!sahara->pkt)
		return -ENOMEM;

	sahara->mhi_dev = mhi_dev;
	sahara->boot_log = !strcmp(id->chan, "BL");
	sahara->rx_len = sahara->boot_log ? 0x1000 : SAHARA_RX_BUF_SIZE;
	sahara->active_image_id = SAHARA_IMAGE_ID_NONE;
	sahara->chunk_len = SAHARA_CHUNK_SIZE;
	sahara->max_pkt = SAHARA_CTL_BUF_SIZE;
	sahara->dev_version = SAHARA_VERSION;
	sahara->dev_compat = SAHARA_VERSION;
	sahara->start_jiffies = jiffies;
	sahara->last_hello = jiffies;
	atomic_set(&sahara->chunks_inflight, 0);
	INIT_WORK(&sahara->rx_work, sahara_rx_work);
	INIT_DELAYED_WORK(&sahara->poll_work, sahara_poll_work);
	dev_set_drvdata(dev, sahara);

	if (!sahara->boot_log) {
		sahara->ctl_buf = devm_kzalloc(dev, SAHARA_CTL_BUF_SIZE, GFP_KERNEL);
		if (!sahara->ctl_buf)
			return -ENOMEM;

		sahara->chunk_buf = devm_kzalloc(dev,
						 (size_t)SAHARA_CHUNK_SIZE * SAHARA_MAX_CHUNKS,
						 GFP_KERNEL);
		if (!sahara->chunk_buf)
			return -ENOMEM;
	}

	/* Events are only polled, start the poller before talking to the device */
	sahara_queue_poll(sahara, SAHARA_POLL_INTERVAL_MS);

	dev_info(dev, "Sahara channels found (ul %d dl %d), preparing transfer\n",
		 mhi_dev->ul_chan_id, mhi_dev->dl_chan_id);

	ret = mhi_prepare_for_transfer(mhi_dev);
	if (ret) {
		dev_err(dev, "failed to prepare MHI channels: %d\n", ret);
		goto err_cancel_poll;
	}

	for (i = 0; i < (sahara->boot_log ? 1 : SAHARA_RX_BUFS); i++) {
		ret = mhi_queue_buf(mhi_dev, DMA_FROM_DEVICE,
				    sahara->rx_buf + i * SAHARA_RX_BUF_SIZE,
				    sahara->rx_len, MHI_EOT);
		if (ret) {
			dev_err(dev, "failed to queue receive buffer: %d\n", ret);
			goto err_unprepare;
		}
	}

	/* The SBL may already be waiting for our HELLO_RESP */
	if (!sahara->boot_log)
		sahara_send_hello_resp(sahara);

	dev_info(dev, "Sahara transfer ready\n");
	return 0;

err_unprepare:
	mhi_unprepare_from_transfer(mhi_dev);
err_cancel_poll:
	cancel_delayed_work_sync(&sahara->poll_work);
	return ret;
}

static void sahara_remove(struct mhi_device *mhi_dev)
{
	struct mhi_sahara *sahara = dev_get_drvdata(&mhi_dev->dev);

	cancel_delayed_work_sync(&sahara->poll_work);
	cancel_work_sync(&sahara->rx_work);
	sahara_release_image(sahara);
	mhi_unprepare_from_transfer(mhi_dev);
}

static void sahara_status_cb(struct mhi_device *mhi_dev, enum mhi_callback cb)
{
	dev_dbg(&mhi_dev->dev, "MHI status callback: %d\n", cb);
}

static const struct mhi_device_id sahara_mhi_match_table[] = {
	{ .chan = "SAHARA" },
	{}
};
MODULE_DEVICE_TABLE(mhi, sahara_mhi_match_table);

static struct mhi_driver sahara_mhi_driver = {
	.id_table = sahara_mhi_match_table,
	.probe = sahara_probe,
	.remove = sahara_remove,
	.status_cb = sahara_status_cb,
	.ul_xfer_cb = sahara_ul_xfer_cb,
	.dl_xfer_cb = sahara_dl_xfer_cb,
	.driver = {
		.name = "mhi_sahara",
	},
};

module_mhi_driver(sahara_mhi_driver);

MODULE_DESCRIPTION("Qualcomm Sahara protocol client over MHI");
MODULE_LICENSE("GPL");
