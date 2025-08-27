//openocd -f scripts/interface/cmsis-dap.cfg -c "adapter speed 5000" -f scripts/target/rp2040.cfg -c "program D:/sono/ETH_2_8_VOIES_ANALOGIQUES/ETH_2_8_VOIES_ANALOGIQUES/build/ETH_2_8_VOIES_ANALOGIQUES.elf verify reset"// https://www.raspberrypi.com/documentation/pico-sdk/index_doxygen.html
// Latence : 1.5 à 2.5 ms de l'entrée ADAT aux sorties analogiques du premier
// module de reception, puis ajout de 500 µs en moyenne par module traversé. 
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/dma.h"
#include "hardware/spi.h"
#include "hardware/pwm.h"
#include "pico/multicore.h"
#include "adat_rx_rp2040_pio0_sm0.pio.h"
#include "adat_rx_rp2040_pio0_sm1.pio.h"

#include "Routines_W5500.h"

#define D1_VERTE gpio_put_masked(0x00000C00, 0x00000800)
#define D1_ROUGE gpio_put_masked(0x00000C00, 0x00000400)
#define D1_OFF gpio_put_masked(0x00000C00, 0x00000000)

int i, j, k, i_dbg;
uint8_t buffer_4_adat[1152]; // 16 trames ADAT
volatile uint ind_lect_adat_4_buffer;
uint8_t tmp;

int dma_chan_4_i2s_1, dma_chan_4_i2s_2;
volatile bool flag_it, flag_it_prec;
uint sm_pio1_sm0;
uint indice_tampon_tx;
uint8_t tampon_tx[640], tampon_rx[640], tampon_dbg[32];

uint16_t PTR_S0_TX_WR;
bool premier_remplissage_ok;
bool reception_ok;
uint8_t compteur_48_octets;
bool chut_sur_adat;
uint64_t t_debut_wd_lien_adat;

uint8_t nivau_canal_1, nivau_canal_1_core_1;

uint32_t uint32_t_dbg;

uint8_t adresse_MAC[6] = {0x00, 0x00, 0x00, 0x06, 0x05, 0x94};

uint8_t retourne_octet(uint8_t o);

void core1_entry()
{
    while (1)
      {
        if ((time_us_64() - t_debut_wd_lien_adat) > 1000)
        D1_ROUGE;
      }
} 

// Version pour 8 trames ADAT. 24 x 8 = 192 octets
// envoyes par un canal DMA.
void dma_handler() {
    if (!flag_it)
        {//gpio_put(15, 1);
            //dma_channel_set_irq0_enabled(dma_chan_4_i2s_2, true);
            flag_it = true;
            dma_hw->ints0 = 1u << dma_chan_4_i2s_1;
            dma_channel_set_write_addr(dma_chan_4_i2s_1, &buffer_4_adat[0], false);
            //ind_lect_adat_4_buffer = 576;
            ind_lect_adat_4_buffer = 384; //576 pour 24 trames ADAT, 384 pour 16 trames ADAT, 192 pour 8 trames ADAT
        }
    else
        {//gpio_put(15, 0);
            //dma_channel_set_irq0_enabled(dma_chan_4_i2s_1, true);
            flag_it = false;
            dma_hw->ints0 = 1u << dma_chan_4_i2s_2;
            //dma_channel_set_write_addr(dma_chan_4_i2s_2, &buffer_4_adat[576], false);
            //dma_channel_set_write_addr(dma_chan_4_i2s_2, &buffer_4_adat[384], false); // pour 16 trames ADAT
            dma_channel_set_write_addr(dma_chan_4_i2s_2, &buffer_4_adat[384], false);
            ind_lect_adat_4_buffer = 0; 
        }              
}

uint8_t retourne_octet(uint8_t o)
    {
        return o;
        tmp = 0;
        for(i=0; i<8; i++)
            {
                tmp>>=1;
                tmp+=(o & 0x80) > 127 ? 0x80 : 0;
                o<<=1;                    
            }
        return tmp;
        
       //return o;
    }

int main() {


    i_dbg = 0;

    stdio_init_all();
    const uint LED_PIN = PICO_DEFAULT_LED_PIN;
    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);

    //gpio_init(15);
    //gpio_set_dir(15, GPIO_OUT);
    //gpio_put(15, 0);

    //gpio_init(14);
    //gpio_set_dir(14, GPIO_OUT);

    //gpio_init(9);
    //gpio_set_dir(9, GPIO_IN);

    // LED D1 Etats sys
    gpio_init(10);
    gpio_set_dir(10, GPIO_OUT);
    gpio_init(11);
    gpio_set_dir(11, GPIO_OUT);
    D1_ROUGE;

    //gpio_init(1);
    //gpio_set_dir(1, GPIO_OUT);
    /*
    for(;;)
        {
            gpio_put(LED_PIN, 0);
            sleep_ms(400);
            gpio_put(LED_PIN, 1);
            break;
            sleep_ms(400);
        }
    */

// Installation de deux canaux DMA chaines qui alimentent la sortie I2S
    // via la machine 2 du PIO0.
    flag_it = false;
    ind_lect_adat_4_buffer = 0;
    dma_chan_4_i2s_1 = dma_claim_unused_channel(true);
    dma_chan_4_i2s_2 = dma_claim_unused_channel(true);    
    // DMA 1, envoi de la parie basse du buffer.
    dma_channel_config c1 = dma_channel_get_default_config(dma_chan_4_i2s_1);
    channel_config_set_transfer_data_size(&c1, DMA_SIZE_32);
    channel_config_set_read_increment(&c1, false);
    channel_config_set_write_increment(&c1, true);
    channel_config_set_chain_to(&c1, dma_chan_4_i2s_2);
    channel_config_set_dreq(&c1, DREQ_PIO0_RX1);
    dma_channel_set_irq0_enabled(dma_chan_4_i2s_1, true);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_handler);
    irq_set_enabled(DMA_IRQ_0, true);

    dma_channel_configure(
        dma_chan_4_i2s_1,
        &c1,
        &buffer_4_adat[0], // A ecrire a la base du buffer,
        &pio0_hw->rxf[1], // Write address (only need to set this once)
        96, // 48 mots de 4 octets
        false             // Don't start yet
    );

    // DMA 2, envoi de la parie haute du buffer.
    dma_channel_config c2 = dma_channel_get_default_config(dma_chan_4_i2s_2);
    channel_config_set_transfer_data_size(&c2, DMA_SIZE_32);
    channel_config_set_read_increment(&c2, false);
    channel_config_set_write_increment(&c2, true);
    channel_config_set_chain_to(&c2, dma_chan_4_i2s_1);
    channel_config_set_dreq(&c2, DREQ_PIO0_RX1);
    dma_channel_set_irq0_enabled(dma_chan_4_i2s_2, true);

    dma_channel_configure(
        dma_chan_4_i2s_2,
        &c2,
        //&buffer_4_adat[576],
        &buffer_4_adat[384], // A ecrire dans la seconde partie du buffer,
        &pio0_hw->rxf[1], // Write address (only need to set this once)
        96, // 48 mots de 4 octets.
        false             // Don't start yet
    );

    // PIO 0, machine 0 : : Convertisseur NRZI -> NRZ
    uint offset_pio0_sm0 = pio_add_program(pio0, &adat_rx_rp2040_pio0_sm0_program);
    uint sm_pio0_sm0 = pio_claim_unused_sm(pio0, true);
    adat_rx_rp2040_pio0_sm0_program_init(pio0, sm_pio0_sm0, offset_pio0_sm0, 2);

    // PIO 0, machine 1 
    uint offset_pio0_sm1 = pio_add_program(pio0, &adat_rx_rp2040_pio0_sm1_program);
    uint sm_pio0_sm1 = pio_claim_unused_sm(pio0, true);
    adat_rx_rp2040_pio0_sm1_program_init(pio0, sm_pio0_sm1, offset_pio0_sm1, 2, 8);

    //gpio_init(1);
    //gpio_set_dir(1, GPIO_IN);
    //gpio_set_pulls(1, true, false);
    //gpio_set_input_hysteresis_enabled(1, true);
    /*
    gpio_init(28);
    gpio_set_dir(28, GPIO_IN);
    */

/*
    gpio_init(0);
    gpio_set_dir(0, GPIO_OUT);
    for(;;)
        {
            gpio_put(15, 1);
            sleep_ms(400);
            gpio_put(15, 0);
            sleep_ms(400);
        }
        */
        

    //for(;;) gpio_put(0, gpio_get(28));

    memset(buffer_4_adat, 0x00, sizeof (buffer_4_adat));

    //pio_sm_set_enabled(pio0, sm_pio0_sm0, true);
    pio_sm_set_enabled(pio0, sm_pio0_sm1, true);
/*
    for(i=0; i<1; i++) // Pour que la machine ne soit pas bloquee
        {              // le temps du demarrage du DMA.
            pio_sm_put_blocking(pio0, sm_pio0_sm1, 47);
        }
*/    
    gpio_put(LED_PIN, 1);
    sleep_ms(400);
/*
    for(i=0; i<1; i++) // Pour que la machine ne soit pas bloquee
        {              // le temps du demarrage du DMA.
            uint32_t_dbg = pio_sm_get_blocking(pio0, sm_pio0_sm1);
        }

    for(;;);
*/
memset(buffer_4_adat, 0x00, sizeof (buffer_4_adat));
/*
for(i=0; i<384; i+=24)
        {
            buffer_4_adat[i+0] = 0x4F;
            buffer_4_adat[i+2] = 0x6A;
        }
*/
    //dma_start_channel_mask(1u << dma_chan_4_i2s_1);



//for(;;);


    spi_init(spi1, 50000000);
    gpio_set_function(28, GPIO_FUNC_SPI); // MISO
    gpio_set_function(26, GPIO_FUNC_SPI); // SCLK
    gpio_set_function(27, GPIO_FUNC_SPI); // MOSI

    // Pour Picotool
    //bi_decl(bi_4pins_with_func(16, 19, 18, 22, GPIO_FUNC_SPI));

    // W5500_2
    spi_init(spi0, 50000000);
    gpio_set_function(16, GPIO_FUNC_SPI); // MISO
    gpio_set_function(18, GPIO_FUNC_SPI); // SCLK
    gpio_set_function(19, GPIO_FUNC_SPI); // MOSI
/*
    gpio_init(21); // /INT du W5500
    gpio_set_dir(21, GPIO_IN);
*/
    gpio_init(22); // /CS du W5500
    gpio_set_dir(22, GPIO_OUT);
    gpio_put(22, 1);    

    gpio_init(21); // /RESET du W5500
    gpio_set_dir(21, GPIO_OUT);
    gpio_put(21, 1);
    sleep_ms(100);
    gpio_put(21, 0);
    sleep_ms(10);
    gpio_put(21, 1);
    sleep_ms(100);

    gpio_init(17); // /CS du W5500_2
    gpio_set_dir(17, GPIO_OUT);
    gpio_put(17, 1);    

    gpio_init(20); // /RESET du W5500_2
    gpio_set_dir(20, GPIO_OUT);
    gpio_put(20, 1);
    sleep_ms(100);
    gpio_put(20, 0);
    sleep_ms(10);
    gpio_put(20, 1);
    sleep_ms(100);

    // Configuration generale du W5500
    tampon_tx[0] = 0x00;
    tampon_tx[1] = 0x00;
    tampon_tx[2] = 0x04;
    tampon_tx[3] = 0x00;
    tampon_tx[4] = 192;
    tampon_tx[5] = 168;
    tampon_tx[6] = 1;
    tampon_tx[7] = 1;
    tampon_tx[8] = 255;
    tampon_tx[9] = 255;
    tampon_tx[10] = 255;
    tampon_tx[11] = 0;
    tampon_tx[12] = adresse_MAC[0];
    tampon_tx[13] = adresse_MAC[1];
    tampon_tx[14] = adresse_MAC[2];
    tampon_tx[15] = adresse_MAC[3];
    tampon_tx[16] = adresse_MAC[4];
    tampon_tx[17] = adresse_MAC[5];
    tampon_tx[18] = 192;
    tampon_tx[19] = 168;
    tampon_tx[20] = 1;
    tampon_tx[21] = 218;   
    gpio_put(22, 0);
    spi_write_read_blocking(spi1, tampon_tx, tampon_rx, 22);       
    gpio_put(22, 1);

    // Configuration generale du W5500_2 
    gpio_put(17, 0);
    spi_write_read_blocking(spi0, tampon_tx, tampon_rx, 22);       
    gpio_put(17, 1);

    chut_sur_adat = false;

    // Configuration de la socket 0 - UDP pour reception du stream audio
    //W5500_ecrt_Sn_MR(0, 0x82);// UDP, multicast, IGMP V2
    W5500_ecrt_Sn_MR(spi1, 22, 0, 0x84);// MAC RAW avec filtrage
    W5500_ecrt_Sn_RXBUF_SIZE(spi1, 22, 0, 1);
    W5500_ecrt_Sn_TXBUF_SIZE(spi1, 22, 0, 16);
    //W5500_ecrt_Sn_SRC_PORT(0, 0x1DE6);// PORT source (7654) sur la socket 0
    // IP de destination dans S0_DIPR
    //W5500_ecrt_Sn_DEST_MAC(0, 0x01, 0x00, 0x5E, 0x00, 0x00, 0x02);
    W5500_ecrt_Sn_DEST_MAC(spi1, 22, 0, 0x00, 0x00, 0x00, 0x01, 0x07, 0x15);
    //W5500_ecrt_Sn_DEST_IP(0, 239, 0, 0, 2);
    //W5500_ecrt_Sn_DEST_PORT(0, 0x1DE6);// PORT de destination dans S0_DPORT : 7654
    W5500_ecrt_Sn_CR(spi1, 22, 0, 0x01);// Ouverture de la socket 0

    // Cas du W5500_2
    // Configuration de la socket 0 - UDP pour reception du stream audio
    //W5500_ecrt_Sn_MR(0, 0x82);// UDP, multicast, IGMP V2
    W5500_ecrt_Sn_MR(spi0, 17, 0, 0x84);// MAC RAW avec filtrage
    W5500_ecrt_Sn_RXBUF_SIZE(spi0, 17, 0, 1);
    W5500_ecrt_Sn_TXBUF_SIZE(spi0, 17, 0, 16);
    //W5500_ecrt_Sn_SRC_PORT(0, 0x1DE6);// PORT source (7654) sur la socket 0
    // IP de destination dans S0_DIPR
    //W5500_ecrt_Sn_DEST_MAC(0, 0x01, 0x00, 0x5E, 0x00, 0x00, 0x02);
    W5500_ecrt_Sn_DEST_MAC(spi0, 17, 0, 0x00, 0x00, 0x00, 0x01, 0x07, 0x15);
    //W5500_ecrt_Sn_DEST_IP(0, 239, 0, 0, 2);
    //W5500_ecrt_Sn_DEST_PORT(0, 0x1DE6);// PORT de destination dans S0_DPORT : 7654
    W5500_ecrt_Sn_CR(spi0, 17, 0, 0x01);// Ouverture de la socket 0

    PTR_S0_TX_WR = 0x0000;
    premier_remplissage_ok = false;
    compteur_48_octets = 0;
    flag_it_prec = flag_it;

    //sleep_ms(2000);
// DBG
/*    
    // MAC dest
    tampon_tx[3] = 0x00;
    tampon_tx[4] = 0x00;
    tampon_tx[5] = 0x00;
    tampon_tx[6] = 0x01;
    tampon_tx[7] = 0x07;
    tampon_tx[8] = 0x15;
    // MAC src
    tampon_tx[9] = 0x00;
    tampon_tx[10] = 0x00;
    tampon_tx[11] = 0x00;
    tampon_tx[12] = 0x06;
    tampon_tx[13] = 0x05;
    tampon_tx[14] = 0x94;
    // Id protocole
    //tampon_tx[15] = 0x00;
    //tampon_tx[16] = 0x00;

    for(i=0; i<100; i++)
        tampon_tx[i+15] = i;

    tampon_tx[0] = PTR_S0_TX_WR>>8; // Ecriture d'un groupe de 12 octets audio sur la FIFO d'emission du W5500.
    tampon_tx[1] = PTR_S0_TX_WR;
    tampon_tx[2] = 0x14;
    gpio_put(17, 0);
    spi_write_read_blocking(spi_default, tampon_tx, tampon_rx, 115);       
    gpio_put(17, 1);
    PTR_S0_TX_WR+=112;
    tampon_tx[0] = 0x00; // Offset:Mise a jour de PTR_S0_TX_WR
    tampon_tx[1] = 0x24;
    tampon_tx[2] = 0x0C;
    tampon_tx[3] = PTR_S0_TX_WR>>8;
    tampon_tx[4] = PTR_S0_TX_WR;
    gpio_put(17, 0);
    spi_write_read_blocking(spi_default, tampon_tx, tampon_rx, 5);
    gpio_put(17, 1);

    tampon_tx[0] = 0x00; // Offset: Validation de l'ecriture dans S0_CR
    tampon_tx[1] = 0x01;
    tampon_tx[2] = 0x0C;
    tampon_tx[3] = 0x20;
    gpio_put(17, 0);
    spi_write_read_blocking(spi_default, tampon_tx, tampon_rx, 4);
    gpio_put(17, 1);
    for(;;);
*/    
// Fin DBG

    multicore_launch_core1(core1_entry);

    indice_tampon_tx = 15;

    dma_start_channel_mask(1u << dma_chan_4_i2s_1);
    
    for(i=0; i<1; i++) // Pour que la machine ne soit pas bloquee
        {              // le temps du demarrage du DMA.
            pio_sm_put_blocking(pio0, sm_pio0_sm1, 47);
        }
gpio_set_function(22, GPIO_FUNC_SPI); // CS automatique sur spi1

    for(;;) // boucle principale reception flux audio
        {   
            //while (flag_it_prec == flag_it);
            //flag_it_prec = flag_it;
            //gpio_put(15, 1);
            //while ((flag_it && ind_lect_adat_4_buffer == 1152)
                    //|| ((!flag_it) && ind_lect_adat_4_buffer == 576))
            //while ((flag_it && ind_lect_adat_4_buffer == 768) // pour 16 trames ADAT
                    //|| ((!flag_it) && ind_lect_adat_4_buffer == 384))
            // Pour des paquets de 8 trames ADAT
            while ((flag_it && ind_lect_adat_4_buffer == 768)
                    || ((!flag_it) && ind_lect_adat_4_buffer == 384))
                        {
                            gpio_put(LED_PIN, gpio_get(LED_PIN)==1?0:1);
                            //gpio_put(LED_PIN, 0);
                            //pio_sm_put(pio0, sm_pio0_sm1, 47);
                        }
            t_debut_wd_lien_adat = time_us_64();   
            D1_VERTE;
            //gpio_put(15, 0);
            /*
            if (ind_lect_adat_4_buffer == 1152)
                ind_lect_adat_4_buffer = 576;
            else
                ind_lect_adat_4_buffer = 1152;
            continue;
            */
            // pf à pF
            // Canal 1
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+3];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+2];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+1];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+1];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+2];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+3];
            nivau_canal_1 = buffer_4_adat[ind_lect_adat_4_buffer+3];            
            // Canal 2
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+0];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+7];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+6];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+6];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+7];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer];
            // Canal 3
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+5];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+4];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+11];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+11];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+4];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+5];
            // Canal 4
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+10];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+9];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+8];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+8];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+9];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+10];
            // Canal 5
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+15];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+14];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+13];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+13];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+14];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+15];
            // Canal 6
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+12];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+19];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+18];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+18];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+19];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+12];
            // Canal 7
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+17];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+16];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+23];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+23];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+16];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+17];
            // Canal 8
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+22];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+21];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+20];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+20];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+21];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+22];

            ind_lect_adat_4_buffer+=24;
       
            // pf à pF
            // Canal 1
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+3];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+2];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+1];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+1];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+2];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+3];
            nivau_canal_1 = buffer_4_adat[ind_lect_adat_4_buffer+3];
            // Canal 2
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+0];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+7];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+6];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+6];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+7];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer];
            // Canal 3
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+5];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+4];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+11];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+11];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+4];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+5];
            // Canal 4
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+10];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+9];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+8];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+8];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+9];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+10];
            // Canal 5
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+15];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+14];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+13];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+13];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+14];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+15];
            // Canal 6
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+12];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+19];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+18];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+18];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+19];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+12];
            // Canal 7
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+17];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+16];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+23];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+23];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+16];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+17];
            // Canal 8
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+22];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+21];
            //tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+20];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+20];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+21];
            tampon_tx[indice_tampon_tx++] = buffer_4_adat[ind_lect_adat_4_buffer+22];
       
            ind_lect_adat_4_buffer+=24;

            //compteur_48_octets++;
            
            //if (indice_tampon_tx == 591)
            // 207 = 15 (Place laissee au debut de indice_tampon_tx)
            // + 192 octets de data audio. 
            if (indice_tampon_tx == 399) //591 pour 24 trames ADAT, 399 pour 16 trames ADAT, 207 pour 8 trames ADAT
                {   //gpio_put(15, gpio_get(15)==1?0:1);
                    //compteur_48_octets = 0;

                    
                    // MAC dest
                    tampon_tx[3] = 0x00;
                    tampon_tx[4] = 0x00;
                    tampon_tx[5] = 0x00;
                    tampon_tx[6] = 0x01;
                    tampon_tx[7] = 0x07;
                    tampon_tx[8] = 0x15;
                    
                    /*
                    // MAC dest en diffusion
                    tampon_tx[3] = 0xFF;
                    tampon_tx[4] = 0xFF;
                    tampon_tx[5] = 0xFF;
                    tampon_tx[6] = 0xFF;
                    tampon_tx[7] = 0xFF;
                    tampon_tx[8] = 0xFF;
                    */
                    
                    /*
                    // MAC dest pour PC                  
                    tampon_tx[3] = 0x44;
                    tampon_tx[4] = 0x8A;
                    tampon_tx[5] = 0x5B;
                    tampon_tx[6] = 0x5C;
                    tampon_tx[7] = 0x1E;
                    tampon_tx[8] = 0xC9;
                    */
                    
                    // MAC src
                    tampon_tx[9] = 0x00;
                    tampon_tx[10] = 0x00;
                    tampon_tx[11] = 0x00;
                    tampon_tx[12] = 0x06;
                    tampon_tx[13] = 0x05;
                    tampon_tx[14] = 0x94;       

                    tampon_tx[0] = PTR_S0_TX_WR>>8; // Ecriture d'un groupe de 12 octets audio sur la FIFO d'emission du W5500.
                    tampon_tx[1] = PTR_S0_TX_WR;
                    tampon_tx[2] = 0x14;
                    //aller_retour_spi_pio1_sm0(tampon_tx, tampon_rx, 7);
                    //gpio_put(22, 0);
                    //spi_write_read_blocking(spi1, tampon_tx, tampon_rx, 591);
                    // 207 = 192 de data audio + 12 pour les @ MACs
                    // + 3 pour le protocole W5500.
                    spi_write_read_blocking(spi1, tampon_tx, tampon_rx, 399); //591 pour 24 trames ADAT, 399 pour 16 trames ADAT, 207 pour 16 trames ADAT                
                    //gpio_put(22, 1);

                    // W5500_2
                    gpio_put(17, 0);
                    //spi_write_read_blocking(spi1, tampon_tx, tampon_rx, 591);
                    // 207 = 192 de data audio + 12 pour les @ MACs
                    // + 3 pour le protocole W5500.
                    spi_write_read_blocking(spi0, tampon_tx, tampon_rx, 399); //591 pour 24 trames ADAT, 399 pour 16 trames ADAT, 207 pour 16 trames ADAT        
                    gpio_put(17, 1);  
                    
                    //dma_start_channel_mask(0u << dma_tx_spi);
                    //while (dma_channel_is_busy(dma_tx_spi));

                    //PTR_S0_TX_WR+=588;
                    // 204 octets recus: 192 octets Data audio + 12 octets @MACs
                    PTR_S0_TX_WR+=396; //588 pour 24 trames ADAT, 396 pour 16 trames ADAT, 204 pour 8 trames ADAT
                    indice_tampon_tx = 15;

                    tampon_tx[0] = 0x00; // Offset:Mise a jour de PTR_S0_TX_WR
                    tampon_tx[1] = 0x24;
                    tampon_tx[2] = 0x0C;
                    tampon_tx[3] = PTR_S0_TX_WR>>8;
                    tampon_tx[4] = PTR_S0_TX_WR;
                    //gpio_put(22, 0);
                    spi_write_read_blocking(spi1, tampon_tx, tampon_rx, 5);
                    //gpio_put(22, 1);
                    
                    // W5500_2
                    gpio_put(17, 0);
                    spi_write_read_blocking(spi0, tampon_tx, tampon_rx, 5);
                    gpio_put(17, 1);

                    tampon_tx[0] = 0x00; // Offset: Validation de l'ecriture dans S0_CR
                    tampon_tx[1] = 0x01;
                    tampon_tx[2] = 0x0C;
                    tampon_tx[3] = 0x20;
                    //gpio_put(22, 0);
                    spi_write_read_blocking(spi1, tampon_tx, tampon_rx, 4);
                    //gpio_put(22, 1);
                    //i_dbg++;
                    //if (i_dbg == 280) for(;;);

                    gpio_put(17, 0);
                    spi_write_read_blocking(spi0, tampon_tx, tampon_rx, 4);
                    gpio_put(17, 1);
                    }
        }
    return 0;
}
